# CubeSat Solar-Tracking Prototype (ECED 4402)

Group 11's ground-based CubeSat solar-tracking prototype for **ECED 4402 — Real-Time Systems**, built on the **STM32F411RE Nucleo** (**STM32 HAL** + **FreeRTOS**) and **ESP32** (**ESP-IDF**). The CubeSat rotates in yaw using an internal reaction wheel, tilts two solar panels with positional servos, senses light direction and attitude with an LDR array and MPU-6500/9250 IMU, and exchanges commands and telemetry with the ground station over a wireless **ESP32 Wi-Fi UDP** bridge carrying the `cubeSatLink` binary UART protocol.

See [docs/project.md](docs/project.md) for the hardware pin map, operating modes, FreeRTOS architecture, and verification matrix.

---

## Projects in this Repository

- **`Controller/`** — Main CubeSat flight/controller firmware (`CUBESAT_ROLE=CONTROLLER`). Runs FreeRTOS tasks for mode supervision, `ADC1`+DMA2 light sensing, optional `I2C1` IMU (MotionDriver 6.12 DMP/raw), reaction wheel (`TIM2`/`TIM4`), panel servos (`TIM3`), sensor-fusion-assisted manual/automatic yaw control, automatic panel tilt, staggered power budgeting, and `USART6` (`PA11`/`PA12`, `J18` on shield) communications.
- **`GroundStation/`** — Ground Station firmware (`CUBESAT_ROLE=GROUND_STATION`) for a second STM32F411RE Nucleo. Bridges an interactive `USART2` serial CLI (`115200 8N1`) to the Controller over `USART6` (`PA11`/`PA12`).
- **`communications/`** — Shared `cubeSatLink` binary protocol library (CRC-16 CCITT framing, telemetry and actuator diagnostics serialization, and FreeRTOS/HAL UART transport) compiled into both `Controller` and `GroundStation`.
- **`tests/`** — Native C++23 host unit and integration test suite (`tests/run_host_tests.py`) building and running 17 test executables covering mode logic, manual/auto yaw, light processing, IMU quaternion math, power staggering, wheel/panel control and driver registers, actuator supervision, UART framing/arrival timing, and Controller/Ground Station CLI & replies.
- **`ESP32_CubeSat/`** — ESP-IDF project (`cubesatlink`) for the CubeSat-side ESP32 bridge. Hosts a Wi-Fi SoftAP (`CubeSat_UDP_AP`, `192.168.4.1:8888`) and bridges UDP <-> `UART2` (`TX=GPIO17`, `RX=GPIO16`, `115200 8N1`) to the Controller's `USART6` (`J18`).
- **`ESP32_groundstation/`** — ESP-IDF project (`cubesat_groundstation_link`) for the Ground Station-side ESP32 bridge. Connects in Wi-Fi STA mode to `CubeSat_UDP_AP` (`192.168.4.1:8888`) with periodic peer probes and bridges UDP <-> `UART2` (`TX=GPIO17`, `RX=GPIO16`, `115200 8N1`) to the Ground Station's `USART6`.
- **`tools/`** — Laptop helper scripts, including `tools/cubesat_remote.py` for direct UDP console control, link diagnostics (`--check`), and Windows keyboard yaw control (`--keys`) via the CubeSat ESP32 SoftAP.
- **`docs/`** — Project specification and architecture notes (`docs/project.md`), shield schematic (`CubeSat_Nucleo_Shield.pdf`), presentation, and verification matrix.
- **`Core/` & `cmake/`** — STM32CubeMX-generated C11 peripheral initialization, FreeRTOS startup (`CMSIS-RTOS2`), and ARM toolchain configuration.

---

## Prerequisites

- **STM32 firmware builds:** `arm-none-eabi-gcc` / `arm-none-eabi-g++`, CMake (≥ 3.22), and Ninja
- **ESP32 firmware builds:** Espressif **ESP-IDF** (`IDF_PATH` configured and `idf.py` on `PATH`)
- **Host tests & tools:** Python 3 and a C++23-capable host `g++`

---

## Building

All firmware commands are run from the repository root (`cubesat/`).

### 1. CubeSat Controller (`Debug` / `Release`)

Standard build (without IMU):
```sh
cmake --preset Debug
cmake --build --preset Debug
```
For an optimized build, replace `Debug` with `Release`. Output ELF: `build/Debug/cubesat-rtos.elf` (or `build/Release/cubesat-rtos.elf`).

The `DebugImu` preset builds with the bundled MotionDriver 6.12 and DMP enabled. It also drives the VS Code IMU build and flash tasks.

```sh
cmake --preset DebugImu
cmake --build --preset DebugImu
```

For an explicit configuration of the same build, use the commands below.

With **IMU (MotionDriver 6.12 DMP)** enabled (`CUBESAT_IMU_DMP` defaults to `ON` when `CUBESAT_MOTION_DRIVER_DIR` is set):
```sh
cmake --preset Debug -B build/DebugImu \
  -DCUBESAT_MOTION_DRIVER_DIR=Middlewares/Third_Party/MotionDriver \
  -DCUBESAT_IMU_DMP=ON
cmake --build build/DebugImu
```
Output ELF: `build/DebugImu/cubesat-rtos.elf`.

Optional flags:
- `-DCUBESAT_IMU_DMP=OFF` — use raw IMU FIFO instead of DMP quaternions
- `-DCUBESAT_LIGHT_TOP=ON` — enable the optional top LDR channel (`PC4`)

To try either option, use a separate directory with `-B <directory>` and build it with `cmake --build <directory>`.

### 2. Ground Station (`GroundStation`)

```sh
cmake --preset GroundStation
cmake --build --preset GroundStation
```
Output ELF: `build/GroundStation/cubesat-rtos.elf`.

### 3. ESP32 Firmware (`ESP32_CubeSat` / `ESP32_groundstation`)
This project uses two ESP32s as UART-to-Wi-Fi bridges, allowing the Controller and Ground Station to communicate over 2.4 GHz Wi-Fi (`CubeSat_UDP_AP`, `192.168.4.1`, UDP port `8888`). Wire each ESP32's `UART2` (`GPIO17` TX / `GPIO16` RX, `115200 8N1`) to the corresponding Nucleo's `USART6` (`PA11` TX / `PA12` RX) with TX/RX crossed and a shared GND.

On the Controller shield, leave J18 pin 2 disconnected and power the ESP32 separately. [CubeSat bridge](ESP32_CubeSat/README.md) · [Ground Station bridge](ESP32_groundstation/README.md)

To build and flash the ESP32s, use the following commands with only the target ESP32 connected to your system. To use a specific serial port, add `-p <port>` to the `idf.py flash` command.

```sh
# CubeSat-side ESP32
cd ESP32_CubeSat
idf.py build
idf.py flash
```

```sh
# Ground Station-side ESP32
cd ESP32_groundstation
idf.py build
idf.py flash
```


### 4. Host Unit & Integration Tests

```sh
python3 tests/run_host_tests.py
```
Compiles and runs all 17 host test executables under `build/` (pass `--compiler <path>` if `g++` is not on `PATH`).

---

## Usage

- **Ground Station Nucleo CLI:** Connect a serial terminal to the Ground Station Nucleo's `USART2` virtual COM port (`115200 8N1`). Key commands include `help`, `ping`, `mode <0|1|2|3>` (`0=Safe`, `1=Auto`, `2=Manual`, `3=Hibernation`), `yaw <-1000..1000>`, `panel <left|right> <-90..90>`, `status`, `stop`, `estop`, `recover`, `stats`, `logs`, and display modes (`live`, `cmd`, `silent`).
- **Direct Laptop UDP Remote:** Join the `CubeSat_UDP_AP` Wi-Fi network and run `python3 tools/cubesat_remote.py` (supports `--check` for a round-trip link diagnostic without commanding motion, and `--keys` on Windows for keyboard yaw control).
- **Two-Nucleo Bench Direct Wire:** For a wired test without ESP32s, connect the Controller and Ground Station `USART6` pins (`PA11` TX / `PA12` RX) with TX/RX crossed and a shared GND.

On the Ground Station, `logs all` shows up to 512 recent telemetry packets, about 102 seconds at the nominal active rate. For longer recordings, enable session logging in your serial terminal while the console is in `live` mode.

---

## AI-Assisted Development Disclosure

AI coding assistants were used during the development of this repository to assist with software implementation, debugging, host test authoring, code review, and documentation. All AI-assisted code and documentation were reviewed, integrated, and tested by the project members.
