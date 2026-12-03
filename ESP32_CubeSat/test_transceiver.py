import argparse
import socket
import struct
import threading
import time

ESP32_IP = "192.168.4.1"
ESP32_PORT = 8888

SOF = 0xAA
MAX_PAYLOAD_LEN = 64

MSG_TELEMETRY = 0x01
MSG_COMMAND = 0x02

CMD_SET_MODE = 0x10
CMD_MANUAL_CTRL = 0x11
CMD_PING = 0x12

# CommandPayload: cmd_id (u8), arg0 (u8), arg1 (i16) -> 4 bytes
CMD_STRUCT = struct.Struct("<BBh")


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b & 0xFF) << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(msg_type: int, payload: bytes) -> bytes:
    if not (0 <= len(payload) <= MAX_PAYLOAD_LEN):
        raise ValueError(f"Payload length {len(payload)} out of range (0..{MAX_PAYLOAD_LEN})")
    body = bytes([msg_type & 0xFF, len(payload) & 0xFF]) + payload
    crc = crc16_ccitt(body)
    return bytes([SOF]) + body + crc.to_bytes(2, "big")


def build_command(cmd_id: int, arg0: int = 0, arg1: int = 0) -> bytes:
    payload = CMD_STRUCT.pack(cmd_id & 0xFF, arg0 & 0xFF, int(arg1))
    return build_frame(MSG_COMMAND, payload)


class FrameStreamParser:
    """Resilient byte-stream parser for [0xAA][Type][Len][Payload][CRC_HI][CRC_LO]."""

    WAIT_SOF = 0
    WAIT_TYPE = 1
    WAIT_LEN = 2
    READ_PAYLOAD = 3
    READ_CRC_HI = 4
    READ_CRC_LO = 5

    STATE_NAMES = {
        WAIT_SOF: "WAIT_SOF",
        WAIT_TYPE: "WAIT_TYPE",
        WAIT_LEN: "WAIT_LEN",
        READ_PAYLOAD: "READ_PAYLOAD",
        READ_CRC_HI: "READ_CRC_HI",
        READ_CRC_LO: "READ_CRC_LO",
    }

    def __init__(self, timeout_s: float = 0.25) -> None:
        self.timeout_s = timeout_s
        self.reset()
        self.last_byte_time = 0.0

    def reset(self) -> None:
        self.state = self.WAIT_SOF
        self.msg_type = 0
        self.length = 0
        self.payload = bytearray()
        self.rx_crc = 0
        self.raw_frame = bytearray()

    def feed(
        self,
        chunk: bytes,
        now: float | None = None,
        on_crc_error=None,
        on_packet_parsed=None,
    ) -> list[tuple[int, bytes]]:
        if now is None:
            now = time.monotonic()

        frames: list[tuple[int, bytes]] = []
        for b in chunk:
            if self.state != self.WAIT_SOF and (now - self.last_byte_time) > self.timeout_s:
                self.reset()
            self.last_byte_time = now

            if self.state == self.WAIT_SOF:
                if b == SOF:
                    self.raw_frame = bytearray([b])
                    self.payload.clear()
                    self.state = self.WAIT_TYPE

            elif self.state == self.WAIT_TYPE:
                self.raw_frame.append(b)
                self.msg_type = b
                self.state = self.WAIT_LEN

            elif self.state == self.WAIT_LEN:
                self.raw_frame.append(b)
                if b > MAX_PAYLOAD_LEN:
                    if b == SOF:
                        self.raw_frame = bytearray([b])
                        self.payload.clear()
                        self.state = self.WAIT_TYPE
                    else:
                        self.reset()
                else:
                    self.length = b
                    if self.length == 0:
                        self.state = self.READ_CRC_HI
                    else:
                        self.state = self.READ_PAYLOAD

            elif self.state == self.READ_PAYLOAD:
                self.raw_frame.append(b)
                self.payload.append(b)
                if len(self.payload) >= self.length:
                    self.state = self.READ_CRC_HI

            elif self.state == self.READ_CRC_HI:
                self.raw_frame.append(b)
                self.rx_crc = b << 8
                self.state = self.READ_CRC_LO

            elif self.state == self.READ_CRC_LO:
                self.raw_frame.append(b)
                self.rx_crc |= b
                body = bytes([self.msg_type, self.length]) + bytes(self.payload)
                calc_crc = crc16_ccitt(body)
                pkt_payload = bytes(self.payload)
                pkt_type = self.msg_type
                pkt_len = self.length
                pkt_rx_crc = self.rx_crc
                pkt_raw = bytes(self.raw_frame)
                is_valid = pkt_rx_crc == calc_crc

                info = {
                    "valid": is_valid,
                    "type": pkt_type,
                    "len": pkt_len,
                    "payload": pkt_payload,
                    "rx_crc": pkt_rx_crc,
                    "calc_crc": calc_crc,
                    "raw": pkt_raw,
                }
                self.reset()

                if on_packet_parsed is not None:
                    on_packet_parsed(info)

                if is_valid:
                    frames.append((pkt_type, pkt_payload))
                elif on_crc_error is not None:
                    on_crc_error(pkt_type, len(pkt_payload), pkt_rx_crc, calc_crc)

        return frames


class TransceiverState:
    def __init__(self, mode: str = "live") -> None:
        self.lock = threading.Lock()
        self.mode = mode  # "live" | "cmd" | "silent"
        self.telem_count = 0
        self.crc_err_count = 0
        self.last_telemetry: bytes | None = None
        self.last_telemetry_ts: float = 0.0


def rx_worker(sock: socket.socket, stop_event: threading.Event, state: TransceiverState) -> None:
    parser = FrameStreamParser(timeout_s=0.25)

    def handle_packet_parsed(info: dict) -> None:
        with state.lock:
            mode = state.mode
        if mode != "silent":
            rx_zero_note = "  <-- rx_crc is 0x0000" if info["rx_crc"] == 0 else ""
            print(
                f"\n[PARSED] valid={info['valid']} type=0x{info['type']:02X} "
                f"len={info['len']} rx_crc=0x{info['rx_crc']:04X} "
                f"calc_crc=0x{info['calc_crc']:04X}{rx_zero_note}\n"
                f"         payload= {info['payload'].hex(' ')}\n"
                f"         raw=     {info['raw'].hex(' ')}"
            )

    def handle_crc_error(pkt_type: int, pkt_len: int, rx_crc: int, calc_crc: int) -> None:
        with state.lock:
            state.crc_err_count += 1
            mode = state.mode
        if mode != "silent":
            print(
                f"\n[CRC ERR] type=0x{pkt_type:02X} len={pkt_len} "
                f"rx=0x{rx_crc:04X} calc=0x{calc_crc:04X}"
            )

    while not stop_event.is_set():
        try:
            data, addr = sock.recvfrom(1024)
        except TimeoutError:
            continue
        except OSError:
            break

        now = time.monotonic()
        frames = parser.feed(
            data,
            now,
            on_crc_error=handle_crc_error,
            on_packet_parsed=handle_packet_parsed,
        )
        if not frames:
            with state.lock:
                mode = state.mode
            if mode == "live":
                print(f"\n[RAW UDP {len(data)}B from {addr[0]}:{addr[1]}] {data.hex(' ')}")
            continue

        for msg_type, payload in frames:
            if msg_type == MSG_TELEMETRY:
                with state.lock:
                    state.telem_count += 1
                    state.last_telemetry = payload
                    state.last_telemetry_ts = now
                    mode = state.mode
                    count = state.telem_count
                if mode == "live":
                    print(f"\n[TELEMETRY #{count} {len(payload)}B] {payload.hex(' ')}")
            else:
                with state.lock:
                    mode = state.mode
                if mode != "silent":
                    print(f"\n[TYPE_0x{msg_type:02X} {len(payload)}B] {payload.hex(' ')}")


def print_help() -> None:
    print(
        "Commands:\n"
        "  silent / none         -> suppress ALL received output (telemetry, raw, CRC errors)\n"
        "  cmd / quiet           -> pause live telemetry prints (still shows raw/CRC errors)\n"
        "  telem / live          -> resume all live RX prints\n"
        "  last                  -> show most recent telemetry packet, RX count, & CRC error count\n"
        "  ping                  -> send Ping command\n"
        "  mode <0|1|2>          -> send SetMode command (arg0=mode)\n"
        "  ctrl <arg0> <arg1>    -> send ManualCtrl (u8 arg0, i16 arg1)\n"
        "  raw <hex bytes>       -> send arbitrary raw UDP bytes (e.g. 'raw AA 02 ...')\n"
        "  peer                  -> send 'hello_gs' to register/refresh UDP peer on ESP32\n"
        "  help                  -> show this help\n"
        "  quit                  -> exit"
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="CubeSat UDP bridge transceiver")
    ap.add_argument(
        "-s", "--silent",
        action="store_true",
        help="Start with all received output (including errors) suppressed",
    )
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.settimeout(0.25)

    initial_mode = "silent" if args.silent else "live"
    state = TransceiverState(mode=initial_mode)
    stop_event = threading.Event()
    listener = threading.Thread(target=rx_worker, args=(sock, stop_event, state), daemon=True)
    listener.start()

    target = (ESP32_IP, ESP32_PORT)
    sock.sendto(b"hello_gs", target)
    print(f"Listening on {sock.getsockname()}, sent initial peer probe to {ESP32_IP}:{ESP32_PORT}")
    print(f"Initial RX print mode: {initial_mode}")
    print_help()

    try:
        while True:
            line = input("> ").strip()
            if not line:
                continue
            parts = line.split()
            cmd = parts[0].lower()

            if cmd in ("quit", "exit"):
                break
            elif cmd == "help":
                print_help()
            elif cmd in ("silent", "none"):
                with state.lock:
                    state.mode = "silent"
                print("Switched to SILENT mode (all RX output, including errors, suppressed).")
            elif cmd in ("cmd", "quiet"):
                with state.lock:
                    state.mode = "cmd"
                print("Switched to CMD mode (live telemetry paused; errors/raw still shown).")
            elif cmd in ("telem", "live"):
                with state.lock:
                    state.mode = "live"
                print("Switched to LIVE mode (all RX output enabled).")
            elif cmd == "last":
                with state.lock:
                    pkt = state.last_telemetry
                    count = state.telem_count
                    crc_errs = state.crc_err_count
                    age = time.monotonic() - state.last_telemetry_ts if pkt is not None else -1.0
                if pkt is None:
                    print(f"No valid telemetry received yet (CRC errors: {crc_errs}).")
                else:
                    print(
                        f"Last telemetry (#{count}, {age:.2f}s ago, {len(pkt)}B, "
                        f"CRC errors: {crc_errs}): {pkt.hex(' ')}"
                    )
            elif cmd == "peer":
                sock.sendto(b"hello_gs", target)
                print("Sent peer probe.")
            elif cmd == "ping":
                frame = build_command(CMD_PING, arg0=1, arg1=0)
                sock.sendto(frame, target)
                print(f"TX PING: {frame.hex(' ')}")
            elif cmd == "mode" and len(parts) == 2:
                mode_val = int(parts[1], 0)
                frame = build_command(CMD_SET_MODE, arg0=mode_val, arg1=0)
                sock.sendto(frame, target)
                print(f"TX SET_MODE({mode_val}): {frame.hex(' ')}")
            elif cmd == "ctrl" and len(parts) == 3:
                arg0 = int(parts[1], 0)
                arg1 = int(parts[2], 0)
                frame = build_command(CMD_MANUAL_CTRL, arg0=arg0, arg1=arg1)
                sock.sendto(frame, target)
                print(f"TX MANUAL_CTRL({arg0}, {arg1}): {frame.hex(' ')}")
            elif cmd == "raw" and len(parts) >= 2:
                raw_bytes = bytes.fromhex("".join(parts[1:]))
                sock.sendto(raw_bytes, target)
                print(f"TX RAW ({len(raw_bytes)}B): {raw_bytes.hex(' ')}")
            else:
                print("Unknown or malformed command. Type 'help'.")
    except KeyboardInterrupt:
        print("\nExiting...")
    finally:
        stop_event.set()
        sock.close()
        listener.join(timeout=1.0)


if __name__ == "__main__":
    main()