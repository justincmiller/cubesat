"""Laptop console and keyboard yaw control for the CubeSat ESP32 UDP bridge."""

import argparse
import binascii
import socket
import struct
import threading
import time


MODES = ("Safe", "Auto", "Manual", "Hibernation")
SIMPLE_COMMANDS = {"stop": 0x15, "estop": 0x16, "recover": 0x17, "status": 0x18}
PACKET_LENGTHS = {1: 24, 3: 4, 4: 42, 5: 2}
ACTUATOR_FAULTS = {0: "None", 1: "Emergency", 2: "Driver", 3: "Power"}
POWER_FAULTS = {0: "None", 1: "ActivityTimeout"}
KEYBOARD_DUTY = 750
KEYBOARD_REPEAT_S = 0.1
KEYBOARD_RELEASE_S = 0.2
KEYBOARD_MAX_TURN_S = 0.9
KEYBOARD_REARM_S = 0.3
TELEMETRY_TIMEOUT_S = 0.65
TRACE_DURATION_S = 8.0
TRACE_STATUS_PERIOD_S = 0.1


def encode_command(command_id, arg0=0, arg1=0):
    body = struct.pack("<BBBBh", 2, 4, command_id, arg0, arg1)
    return b"\xaa" + body + struct.pack(">H", binascii.crc_hqx(body, 0xFFFF))


def parse_command(line):
    command, *args = line.lower().split()
    if command in SIMPLE_COMMANDS and not args:
        return SIMPLE_COMMANDS[command], 0, 0
    if command == "ping" and not args:
        return 0x12, 1, 0
    if command == "mode" and len(args) == 1:
        mode = int(args[0])
        if 0 <= mode < len(MODES):
            return 0x10, mode, 0
    if command == "yaw" and len(args) == 1:
        duty = int(args[0])
        if -1000 <= duty <= 1000:
            return 0x13, 0, duty
    if command == "panel" and len(args) == 2 and args[0] in ("left", "right"):
        degrees = int(args[1])
        if -90 <= degrees <= 90:
            return 0x14, int(args[0] == "right"), degrees * 100
    if command == "turn" and len(args) in (1, 2):
        degrees = int(args[0])
        speed = int(args[1]) if len(args) == 2 else 30
        if 3 <= abs(degrees) <= 60 and 10 <= speed <= 60 and abs(degrees) * 100 <= speed * 160:
            return 0x19, speed, degrees * 100
    raise ValueError("Unknown command or arguments out of range. See the command examples.")


class FrameReader:
    """The bridge can split one UART frame across several UDP datagrams."""

    def __init__(self):
        self.buffer = bytearray()
        self.last_received = 0.0

    def feed(self, data, now):
        if now - self.last_received > 0.25:
            self.buffer.clear()
        self.last_received = now
        self.buffer.extend(data)
        while self.buffer:
            start = self.buffer.find(b"\xaa")
            if start < 0:
                self.buffer.clear()
                return
            del self.buffer[:start]
            if len(self.buffer) < 3:
                return
            kind, length = self.buffer[1:3]
            if PACKET_LENGTHS.get(kind) != length:
                del self.buffer[0]
                continue
            frame_size = length + 5
            if len(self.buffer) < frame_size:
                return
            body = self.buffer[1:frame_size - 2]
            expected_crc = int.from_bytes(self.buffer[frame_size - 2:frame_size], "big")
            if binascii.crc_hqx(body, 0xFFFF) != expected_crc:
                del self.buffer[0]
                continue
            del self.buffer[:frame_size]
            yield kind, bytes(body[2:])


def describe_frame(kind, payload):
    if kind == 1:
        mode, pitch, roll, yaw, *_ = struct.unpack("<Bxhhh8H", payload)
        label = MODES[mode] if mode < len(MODES) else str(mode)
        return f"{label} | yaw {yaw / 100:+.2f}° pitch {pitch / 100:+.2f}° roll {roll / 100:+.2f}°"
    if kind == 3 and payload[0] == 0x12:
        return "Ping acknowledged."
    if kind == 4 and payload[0] == 1:
        duty = struct.unpack_from("<h", payload, 13)[0]
        actuators = []
        for name, offset in (("Wheel", 11), ("Left panel", 16), ("Right panel", 23)):
            fault = ACTUATOR_FAULTS.get(payload[offset], f"Unknown ({payload[offset]})")
            ready = "ready" if payload[offset + 1] & 1 else "unready"
            actuators.append(f"{name} {ready}, fault {fault}")
        power = POWER_FAULTS.get(payload[30], f"Unknown ({payload[30]})")
        return (f"Wheel duty {duty:+d} permille | {' | '.join(actuators)} | "
                f"Power fault {power}, revoked mask 0x{payload[33]:02X}")
    if kind == 5:
        result = "accepted" if payload[1] == 1 else "rejected"
        return f"Command 0x{payload[0]:02X} {result}."
    return None


def check_link(sock):
    """Probe the full laptop-to-controller round trip without commanding motion."""
    reader = FrameReader()
    received_bytes = 0
    telemetry_seen = False
    for attempt in range(1, 4):
        print(f"Sending Ping ({attempt}/3).", flush=True)
        sock.send(encode_command(0x12, 1))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            try:
                data = sock.recv(4096)
            except TimeoutError:
                continue
            received_bytes += len(data)
            for kind, payload in reader.feed(data, time.monotonic()):
                if kind == 3 and payload == bytes((0x12, 1, 0, 0)):
                    print("Ping acknowledged. The UDP and controller serial paths work in both directions.")
                    return 0
                if kind == 1 and not telemetry_seen:
                    telemetry_seen = True
                    print(f"Received controller telemetry: {describe_frame(kind, payload)}", flush=True)
    if telemetry_seen:
        print("Telemetry arrived, but the controller did not acknowledge Ping. Check ESP32 TX to controller RX.")
    elif received_bytes:
        print(f"Received {received_bytes} UDP bytes but no telemetry or Ping acknowledgement. Check the serial protocol and baud rate.")
    else:
        print("No UDP reply. Check that Windows joined CubeSat_UDP_AP, the controller is powered, "
              "and the CubeSat ESP32 is wired to controller USART6.")
    return 1


class Remote:
    def __init__(self, sock):
        self.sock = sock
        self.reader = FrameReader()
        self.telemetry = None
        self.trace_started = None
        self.closed = threading.Event()

    def send(self, *command):
        self.sock.send(encode_command(*command))

    def receive(self):
        first_reply_deadline = time.monotonic() + 2.5
        next_status_at = 0.0
        while not self.closed.is_set():
            now = time.monotonic()
            trace_started = self.trace_started
            tracing = trace_started is not None and now - trace_started < TRACE_DURATION_S
            if tracing and now >= next_status_at:
                try:
                    self.send(SIMPLE_COMMANDS["status"])
                except OSError as error:
                    print(f"\nTrace status request failed: {error}", flush=True)
                next_status_at = now + TRACE_STATUS_PERIOD_S
            elif not tracing and next_status_at:
                print("\nTrace complete.", flush=True)
                next_status_at = 0.0
            try:
                data = self.sock.recv(4096)
            except TimeoutError:
                if first_reply_deadline and time.monotonic() >= first_reply_deadline:
                    print("\nNo CubeSat reply yet. Run with --check to diagnose the link.", flush=True)
                    first_reply_deadline = None
                continue
            except OSError as error:
                if not self.closed.is_set():
                    print(f"\nUDP receive failed: {error}", flush=True)
                    self.closed.wait(0.25)
                continue
            now = time.monotonic()
            for kind, payload in self.reader.feed(data, now):
                first_reply_deadline = None
                report = describe_frame(kind, payload)
                if kind == 1:
                    previous = self.telemetry
                    self.telemetry = (payload[0], now, report)
                    if not tracing and previous and previous[0] == payload[0]:
                        continue
                elif tracing and kind == 4 and payload[0] == 1:
                    duty = struct.unpack_from("<h", payload, 13)[0]
                    waiting = " | waiting for power" if payload[12] & 2 else ""
                    report = f"wheel {duty:+d} permille{waiting}"
                    if payload[11] or payload[30]:
                        report = describe_frame(kind, payload)
                elif tracing and kind == 5 and payload == bytes((0x18, 1)):
                    continue
                if report:
                    if tracing:
                        report = f"[{now - trace_started:5.2f}s] {report}"
                    print(f"\n{report}", flush=True)

    def manual_available(self, now):
        telemetry = self.telemetry
        return telemetry is not None and telemetry[0] == 2 and now - telemetry[1] < TELEMETRY_TIMEOUT_S


def line_mode(remote):
    print("Commands: ping, mode 0–3, yaw 750, turn -15 20, panel left 10, status, stop, estop, recover, telem, trace, quit")
    while True:
        line = input("cubesat> ").strip()
        if not line:
            continue
        if line.lower() in ("quit", "exit"):
            return
        if line.lower() == "trace":
            remote.trace_started = time.monotonic()
            print("Tracing yaw and applied wheel duty for 8 seconds. Enter the turn command now.", flush=True)
            continue
        if line.lower() == "telem":
            telemetry = remote.telemetry
            if telemetry is None or time.monotonic() - telemetry[1] >= TELEMETRY_TIMEOUT_S:
                print("Waiting for fresh telemetry.")
            else:
                print(telemetry[2])
            continue
        try:
            remote.send(*parse_command(line))
        except (ValueError, OSError) as error:
            print(error)


def read_key(console):
    key = console.getwch().lower()
    if key in ("\x00", "\xe0"):
        return {"k": "left", "m": "right"}.get(console.getwch().lower(), "")
    return key


def keyboard_mode(remote, console):
    print("M enters Manual. Hold Left/A or Right/D to yaw. Space stops. X e-stops. Esc quits.")
    print("Keyboard drive requires fresh Manual telemetry. Release stops renewing yaw.")
    duty = 0
    last_key_at = 0.0
    last_send_at = 0.0
    turn_started_at = 0.0
    wait_for_release = False
    try:
        while True:
            now = time.monotonic()
            if wait_for_release and now - last_key_at >= KEYBOARD_REARM_S:
                wait_for_release = False
            if duty and now - turn_started_at >= KEYBOARD_MAX_TURN_S:
                remote.send(0x13, 0, 0)
                duty = 0
                wait_for_release = True
                print("Keyboard turn limit reached. Release the direction key before turning again.", flush=True)
            if duty and (now - last_key_at >= KEYBOARD_RELEASE_S or not remote.manual_available(now)):
                remote.send(0x13, 0, 0)
                duty = 0

            if not console.kbhit():
                time.sleep(0.01)
                continue

            key = read_key(console)
            if key in ("\x1b", "q", "\x03"):
                return
            if key in (" ", "x"):
                remote.send(SIMPLE_COMMANDS["stop" if key == " " else "estop"])
                duty = 0
                wait_for_release = True
                last_key_at = now
            elif key == "m":
                remote.send(0x10, 2)
            elif key in ("left", "a", "right", "d"):
                requested = -KEYBOARD_DUTY if key in ("left", "a") else KEYBOARD_DUTY
                last_key_at = now
                if wait_for_release or not remote.manual_available(now):
                    continue
                if requested != duty or now - last_send_at >= KEYBOARD_REPEAT_S:
                    remote.send(0x13, 0, requested)
                    if not duty:
                        turn_started_at = now
                    duty = requested
                    last_send_at = now
    finally:
        if duty:
            try:
                remote.send(0x13, 0, 0)
            except OSError:
                pass  # The firmware still expires the last Manual command.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=8888)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--keys", action="store_true", help="use Windows keyboard controls instead of line commands")
    modes.add_argument("--check", action="store_true", help="check for a controller Ping reply without moving anything")
    args = parser.parse_args()
    if args.keys:
        try:
            import msvcrt
        except ImportError:
            parser.error("--keys requires a Windows console")

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((args.host, args.port))
            sock.settimeout(TRACE_STATUS_PERIOD_S)
            local = sock.getsockname()
            print(f"UDP {local[0]}:{local[1]} -> {args.host}:{args.port}", flush=True)
            if args.check:
                return check_link(sock)
            remote = Remote(sock)
            remote.send(0x12, 1)  # Registers this socket as the bridge's reply destination.
            receiver = threading.Thread(target=remote.receive)
            receiver.start()
            try:
                if args.keys:
                    keyboard_mode(remote, msvcrt)
                else:
                    line_mode(remote)
            finally:
                remote.closed.set()
                receiver.join()
    except (KeyboardInterrupt, EOFError):
        pass
    except OSError as error:
        raise SystemExit(f"UDP error: {error}") from error


if __name__ == "__main__":
    raise SystemExit(main())
