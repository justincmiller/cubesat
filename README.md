# CubeSat Solar-Tracking Prototype (ECED 4402)

Group 11's ground-based CubeSat solar-tracking prototype for **ECED 4402 — Real-Time Systems**, built on the **STM32F411RE Nucleo** (**STM32 HAL** + **FreeRTOS**) and **ESP32** (**ESP-IDF**). The CubeSat rotates in yaw using an internal reaction wheel, tilts two solar panels with positional servos, senses light direction and attitude with an LDR array and MPU-6500/9250 IMU, and exchanges commands and telemetry with the ground station over a wireless **ESP32 Wi-Fi UDP** bridge carrying the `cubeSatLink` binary UART protocol.

See [docs/project.md](docs/project.md) for the hardware pin map, operating modes, FreeRTOS architecture, and verification matrix.

---

## Projects in this Repository

- **`Controller/`** — Main CubeSat flight/controller firmware (`CUBESAT_ROLE=CONTROLLER`). Runs FreeRTOS tasks for mode supervision, `ADC1`+DMA light sensing, optional `I2C1` IMU (MotionDriver 6.12 DMP/raw), reaction wheel (`TIM2`/`TIM4`), panel servos (`TIM3`), staggered power budgeting, and `USART1` communications.
- **`GroundStation/`** — Ground Station firmware (`CUBESAT_ROLE=GROUND_STATION`) for a second STM32F411RE Nucleo. Bridges an interactive `USART2` serial CLI (115200 8N1) to the Controller over `USART1`.
- **`communications/`** — Shared `cubeSatLink` binary protocol library (CRC-16 CCITT framing, actuator diagnostics serialization, and FreeRTOS/HAL UART transport) compiled into both `Controller` and `GroundStation`.
- **`tests/`** — Native C++23 host unit and integration test suite (`tests/run_host_tests.py`) covering mode logic, light processing, IMU quaternion math, power staggering, wheel/panel control and driver registers, actuator supervision, and Ground Station CLI/replies.
- **`ESP32_CubeSat/`** — ESP-IDF project (`cubesatlink`) for the CubeSat-side ESP32 communications bridge connected to the STM32 Controller over UART (`USART1`).
- **`ESP32_groundstation/`** — ESP-IDF project (`cubesat_groundstation_link`) for the Ground Station-side ESP32 wireless/link interface.
- **`Core/` & `cmake/`** — STM32CubeMX-generated C11 peripheral initialization, FreeRTOS startup (`CMSIS-RTOS2`), and ARM toolchain configuration.

---

## Prerequisites

- **STM32 firmware builds:** `arm-none-eabi-gcc` / `arm-none-eabi-g++`, CMake (≥ 3.22), and Ninja
- **ESP32 firmware builds:** Espressif **ESP-IDF** (`IDF_PATH` configured and `idf.py` on `PATH`)
- **Host tests:** Python 3 and a C++23-capable host `g++`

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

With **IMU (MotionDriver 6.12 DMP)** enabled:
```sh
cmake --preset Debug \
  -DCUBESAT_MOTION_DRIVER_DIR=Middlewares/Third_Party/MotionDriver \
  -DCUBESAT_IMU_DMP=ON
cmake --build --preset Debug
```
Optional flags:
- `-DCUBESAT_IMU_DMP=OFF` — use raw IMU FIFO instead of DMP quaternions
- `-DCUBESAT_LIGHT_TOP=ON` — enable the optional top LDR channel (`PC4`)

### 2. Ground Station (`GroundStation`)

```sh
cmake --preset GroundStation
cmake --build --preset GroundStation
```
Output ELF: `build/GroundStation/cubesat-rtos.elf`.

### 3. ESP32 Firmware (`ESP32_CubeSat` / `ESP32_groundstation`)
This project uses two ESP32s as USART-to-Wifi bridges, allowing the Controller and Ground Station to communicate over 2.4GHz wifi.

To build and flash the ESP32s, use the following commands with only the target ESP32 connected to your system. To use a specific port, the -p flag can be added to the idf.py flash command.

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
---

## AI-Assisted Development Disclosure

AI coding assistants were used during the development of this repository to assist with software implementation, debugging, host test authoring, code review, and documentation. All AI-assisted code and documentation were reviewed, integrated, and tested by the project members.
