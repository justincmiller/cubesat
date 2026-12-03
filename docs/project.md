# CubeSat project context

**ECED 4402 — Real-Time Systems | 2 December 2026**

This is a ground-based classroom prototype, not an operational spacecraft. The body rotates in yaw on a passive bearing-supported vertical shaft using an internal reaction wheel; two solar panels tilt on horizontal axes using positional servos. The objective is to acquire the dominant light source and orient the body and panels towards it. Indoor testing uses a lamp; LDR balance is a pointing proxy, not a direct measurement of generated solar power.

## 1. Current firmware baseline

The following describes the firmware source. On-target verification is pending.

- `Controller/Src/controller_task.cpp` runs the controller task at priority 24 with a 100 ms command and telemetry snapshot period. The task owns the `Controller` mode state and processes up to 16 queued commands per cycle. It toggles LD2 every second during idle link operation and reports optional IMU diagnostics every 500 ms. The task uses 256 stack words by default and 384 when IMU bring-up adds USART2 diagnostics.
- `Controller/Inc/controller_task.h` declares the C-compatible `Controller_Init()` function. `Core/Src/freertos.c` calls it inside `MX_FREERTOS_Init()`. `main.c` calls `osKernelInitialize()`, `MX_FREERTOS_Init()`, then `osKernelStart()`. `Controller/Inc/Controller.hpp` declares the C++ class.
- CMake target `cubesat-rtos`; C11 generated code and C++23 application code; Debug, Release and GroundStation Ninja presets, ARM GNU hard-float Cortex-M4 toolchain, no C++ exceptions or RTTI. Output normally `build/Debug/cubesat-rtos.elf`.
- CubeMX initializes GPIO, USART2, I2C1 and USART1. TIM11 provides the HAL timebase. USART2 is the controller IMU diagnostic port or the ground station console, depending on the build. ADC and actuator PWM still require configuration and bring-up.
- Both roles use CubeSatLink on USART1 (PA9 TX, PA10 RX, 115200 baud, 8N1, no hardware flow control, IRQ priority 5). This is also the intended ESP32 interface. For a two-Nucleo bench test, build the second board with the GroundStation preset, cross TX and RX, and connect ground. The link-test controller accepts mode commands and returns simulated telemetry as a step towards FR-01, FR-05 and FR-09. Actuator control, ESP32 integration and on-target verification remain pending.
- `Core/Inc/FreeRTOSConfig.h`: FreeRTOS 10.3.1 configuration, 1 kHz tick, preemption enabled, 56 priorities, heap_4 with 32 KiB heap, static and dynamic allocation supported, timers enabled (priority 2), stack-overflow checking level 2, malloc-failure hook and stack high-water API enabled. NVIC library syscall threshold is 5 (numerically lower IRQ priorities must not call RTOS APIs). Existing fault hooks are empty; `Error_Handler()` disables interrupts and loops, but does not explicitly make actuator outputs safe. Correct before powered actuator tests. Verify floating-point context handling against the bundled ARM_CM4F port before relying on floating-point control across tasks.

Source links: [CMakeLists.txt](https://github.com/justincmiller/cubesat/blob/main/CMakeLists.txt), [CMakePresets.json](https://github.com/justincmiller/cubesat/blob/main/CMakePresets.json), [controller_task.cpp](../Controller/Src/controller_task.cpp), [freertos.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/freertos.c), [main.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/main.c), [FreeRTOSConfig.h](https://github.com/justincmiller/cubesat/blob/main/Core/Inc/FreeRTOSConfig.h).

## 2. Hardware interface

Design basis: shield rev. 0.1 and consolidated CubeSat design context (29 November 2026). Confirm against as-built wiring and the CubeMX alternate-function configuration before enabling outputs. The same mapping applies to fallback perfboard wiring unless explicitly revised.

| Device/signal | STM32 connection | Notes |
|---|---|---|
| Front LDR UL, UR, LL, LR | PA0 / ADC1_IN0, PA1 / IN1, PA4 / IN4, PB0 / IN8 | J7; fine light direction |
| Left, right, rear LDRs | PC2 / IN12, PC3 / IN13, PB1 / IN9 | J8–J10; coarse acquisition |
| Optional top LDR | PC4 / IN14 | J11; do not require if absent |
| MPU9250-series IMU | PB8 / I2C1_SCL, PB9 / I2C1_SDA; PC6 / IMU_INT | J6; verify module identity, address and axes |
| Left/right MG90S servos | PA6 / TIM3_CH1, PA7 / TIM3_CH2 | J12/J13; shared nominal 50 Hz PWM; calibrate centres, directions, pulse and travel limits |
| DRV8833 wheel inputs | PB6 / RW_IN1, PB10 / RW_IN2 | J14/J15; verify actual module mapping and PWM timer assignments |
| Wheel enable | PC7 / RW_ENABLE | 10 kΩ pull-down; verify nSLEEP polarity and disable behaviour |
| Optional wheel speed | PA8 / RW_SPEED | J20; feedback sensor installation unconfirmed |
| ESP32 UART | PA9 / USART1_TX, PA10 / USART1_RX | J21; cross TX/RX at ESP32, common ground, 3.3 V logic |

LDR dividers use a 3.3 V supply and 10 kΩ pull-downs; increasing light nominally increases ADC counts. The motor is the planned RF-500TB-14415 brushed DC motor and a DRV8833 driver. The intended power source is a single-cell battery with Waveshare Solar Power Manager (D), regulated 5 V / 3 A output; two 12 V / 2 W panels feed its solar input in parallel. Use a suitable regulated bench supply if needed. Do not assume the current budget is validated. There is no dedicated battery-current or solar-power measurement circuit in the shield. Test wheel retention, balance, guard, travel limits and power integrity before combined movement.

## 3. Operating modes

The three user-facing modes below are confirmed project intent. Startup and transition policies are proposed implementation decisions, subject to team review.

| Mode | Behaviour |
|---|---|
| Sleep / power saving | No autonomous or manual motion; disable wheel drive, keep servos in a verified safe non-moving condition, block or reduce sensing/control/telemetry activity. Keep ESP32 communication and the STM32 command reception path available for activation. |
| Manual | Accept validated user commands for yaw movement and panel position through ESP32. Do not run automatic tracking. Enforce travel/output limits and a manual-motion command timeout. |
| Automatic | Acquire the dominant light source using coarse LDRs; refine yaw alignment using the front array and IMU feedback as available. Tilt both panels towards the light using calibrated geometry, then maintain alignment and reacquire when needed. |

Recommended internal state: `Fault` (not a fourth user-facing mode), with safe outputs and explicit recovery. Proposed startup state: Sleep. A single supervisor owns the state machine; validated commands request transitions. On mode change cancel old commands, stop previous control outputs safely, and reset controller state. Require a fresh command or sensor frame before enabling movement. Reject invalid mode commands without changing state. On critical faults disable wheel drive and inhibit further commanded panel motion; distinguish disabling drive from the wheel physically stopping. A servo that holds a position may still draw current; do not assume disabling PWM safely holds or powers off a panel.

Sleep initially means application-level standby, not STM32 STOP/STANDBY. Do not disable the UART wake path or assume tickless idle alone reduces total board power. True low-power modes may be added only after verifying clock restoration, UART wake/reception, ESP32 availability and current reduction. Measure sleep versus active current if claiming a power saving.

### Implemented bench mode handling

- **Sleep and wake (FR-01, FR-04, FR-05, FR-09).** The controller starts in Hibernation, which implements Sleep on the bench. The ground-station commands are `mode 0` for Safe, `mode 1` for Auto, `mode 2` for Manual and `mode 3` for Hibernation. CubeSatLink answers Ping in every mode. The nominal telemetry interval is 1 s in Hibernation and Safe and 200 ms in Manual and Auto. The optional IMU bring-up task and USART2 diagnostics still run independently for bench testing.
- **Manual command lifetime (FR-01 through FR-04, FR-10).** Wait for Manual to appear in telemetry before sending `ctrl <arg0> <arg1>`. A `ManualCtrl` command must be decoded after entry into Manual. Real mode changes clear the simulated pitch and roll setpoints. The provisional command timeout is 500 ms from decode and the controller checks expiry on each 100 ms cycle. The values remain simulated fields pending calibrated actuator limits and drivers.
- **Automatic selection (FR-01, FR-06 through FR-09).** The controller reports Automatic mode as Auto in telemetry and rejects manual commands in that mode. Light acquisition, tracking, and panel positioning require the LDR and actuator integration. The bench mode handler produces no actuator output.

## 4. Proposed FreeRTOS architecture

Extend the existing `Controller/` layout rather than introducing a parallel application framework. Separate drivers, pure control logic and task entry functions as complexity warrants. Suggested initial task parameters (not measured deadlines or final priorities):

| Task | Activation | Native priority | Initial stack (32-bit words) | Ownership |
|---|---|---:|---:|---|
| Supervisor | Command/fault event or 50 ms timeout | 28 | 256 | Mode, enable policy, fault recovery |
| Sensors | 20 ms active (50 Hz), blocked/reduced in Sleep | 26 | 384 | ADC, I2C IMU, sensor validity/timestamps |
| Yaw control | 20 ms active; blocked in Sleep | 25 | 384 | Wheel driver and yaw control |
| Panel control | 100 ms active; blocked in Sleep | 24 | 256 | Servo outputs and panel position targets |
| Communication | UART events; telemetry at 200 ms active, reduced in Sleep | 23 | 512 | ESP32 protocol, RX/TX |

These task priorities fit the existing 56-level configuration and exceed the timer-service priority of 2. Reassess if timer callbacks become time-critical. Higher FreeRTOS task priority numbers mean greater scheduling priority; NVIC priority numbering is reversed. Validate periods and worst-case execution times; do not infer schedulability merely from the table. Hardware PWM runs continuously at its configured frequency independently of task activation periods.

Use a length-one overwrite queue for the latest timestamped sensor snapshot, read with `xQueuePeek()` by multiple consumers. Keep independent validity flags for LDR/IMU data. Use a bounded FIFO for validated commands to the supervisor and notifications or event bits to coordinate state changes and wake blocked tasks. Use explicit fan-out for state changes (do not rely on a single consuming queue to broadcast). Use per-actuator latest-command mailboxes if manual commands require asynchronous delivery. Interrupt callbacks should only capture data/signal completion, using the appropriate `FromISR` APIs. Keep one normal writer per peripheral; implement any immediate safety override so a preempted actuator task cannot re-enable outputs after a fault.

Initial algorithm: compute normalized front-array horizontal error `(R-L)/(R+L)` and vertical error `(U-D)/(U+D)`, with denominator/low-light guards and calibration. Use coarse sensors when the source is outside the front array's usable range. Establish sensor axes and motor reaction direction experimentally. A fixed body-mounted vertical light error estimates source elevation; it is not direct panel-angle feedback. Convert it to calibrated panel setpoints; account for mirrored servo mounting. Use bounded yaw torque commands, gyroscope damping, deadband, reversal/ramp limits and wheel saturation handling. Do not assume wheel speed is measured unless J20 feedback is installed. Without feedback, use conservative time/duty limits and identify the limitation; no indefinite drive or unsafe saturation recovery.

## 5. Functional requirements and demonstration matrix

Confirmed course constraints from team: at least six functional requirements, recorded demo maximum 20 minutes, and complete the verification matrix/checklist during the demo. The following are proposed verifiable requirements for team approval, not previously accepted course requirements. Numerical thresholds should be calibrated and fixed before recording; preserve them for pass/fail evaluation. Use a controlled single dominant lamp, a known starting orientation, angle references, and safe mechanical limits. If comparing two lamps, control their positions/intensity and verify the intended dominant direction independently.

| ID | Functional requirement | Demonstration / pass criterion | Result | Evidence / video time |
|---|---|---|---|---|
| FR-01 | The system shall accept user commands to select Sleep, Manual and Automatic modes. | Select each mode and verify reported state; no conflicting control commands or unexpected motion. | Not tested | — |
| FR-02 | In Manual mode, the system shall command yaw movement in either direction. | Issue left and right commands separately; observe corresponding body movement within the allowed range and stop command response. | Not tested | — |
| FR-03 | In Manual mode, the system shall position both solar panels according to user commands. | Command two distinct safe positions; verify both panels reach the expected physical positions within the agreed angle tolerance. | Not tested | — |
| FR-04 | In Sleep mode, the system shall inhibit commanded actuator motion and suspend or reduce nonessential activity. | Enter Sleep from an active mode; verify wheel drive disabled, no commanded panel motion and reduced task/telemetry activity. Record current if available. | Not tested | — |
| FR-05 | The system shall respond to a valid activation command while in Sleep. | Send activation command without reset or reflash; verify requested active mode and ability to accept a subsequent command. | Not tested | — |
| FR-06 | In Automatic mode, the system shall acquire the dominant light source in yaw. | Begin off-axis; verify yaw turns towards the dominant source and reaches the agreed alignment band within the agreed acquisition time. Repeat with the source on the other side if practical. | Not tested | — |
| FR-07 | In Automatic mode, the system shall tilt both panels towards the acquired light source. | Place the lamp at a known elevation; verify both panel normals align within the agreed angular tolerance and remain within mechanical limits. | Not tested | — |
| FR-08 | In Automatic mode, the system shall reacquire the dominant light source after its position changes. | Move the lamp to a second reachable position; verify renewed tracking and convergence within the agreed alignment/time limits. | Not tested | — |
| FR-09 | The system shall report its operating mode and relevant tracking status to the user. | Observe mode plus LDR readings/error or equivalent tracking status on the ESP32 user interface; verify values respond to a known mode or lighting change. | Not tested | — |
| FR-10 | The system shall inhibit unsafe wheel commands when required input data is stale or invalid. | Trigger a controlled stale-data/command condition using a safe test setup; verify wheel output disabled within the agreed timeout and no unexpected restart. | Not tested | — |

Suggested acceptance parameters to settle before the demo: manual and automatic response time, yaw/panel angular tolerance, acquisition time, minimum usable light level, stale-data/manual-command timeout, servo travel bounds, safe wheel duty and duration. The historical 90° yaw in approximately 10 s is only a planning target. Do not use it as a guaranteed requirement. An additional quantitative power-saving criterion (e.g. measured lower average supply current in Sleep than in a defined active state) is recommended if suitable instrumentation is available. A software standby demonstration alone does not establish energy savings.

## 6. Demonstration plan (proposed 18-minute allocation)

| Time budget | Activity | Requirements |
|---|---|---|
| 2 min | Explain prototype, architecture, setup and test conditions | — |
| 4 min | Manual mode: yaw in both directions, panel positions, telemetry | FR-01–03, FR-09 |
| 3 min | Enter Sleep, verify inactivity, activate without reset | FR-04–05 |
| 6 min | Automatic acquisition, tilt and reacquisition | FR-06–08, FR-09 |
| 2 min | Controlled fault/timeout and safe response | FR-10 |
| 1 min | Review matrix and actual pass/fail results | All |

Allow the remaining 2 minutes for transitions or retests. Record actual measurements, video timestamps and Pass / Fail / Not tested in the matrix during the recording; explain any failure or omitted test. Do not claim an unmeasured timing, power or pointing result. Keep a copy of the final matrix with the demonstration submission. Capture RTOS task timing, stack high-water marks and heap usage if possible for technical documentation.

## 7. Implementation priorities and open decisions

1. Configure and independently test GPIO/PWM, ADC, IMU and ESP32 UART; preserve TIM11 HAL timebase and safe boot outputs.
2. Implement the supervisor, command protocol and Sleep/Manual transitions; establish bounded actuator drivers and safe timeout/fault handling before powered tests.
3. Implement sensor snapshots, automatic yaw acquisition and fine tracking; integrate panel positioning and reacquisition.
4. Integrate telemetry, test concurrent operation, measure task timing and memory, tune limits, finalize acceptance criteria and rehearse the demonstration.

Open items: actual hardware assembly and pin verification; ESP32 protocol/UI and activation semantics; calibrated LDR geometry/thresholds, IMU axes/bias and servo travel; wheel speed sensing and safe saturation strategy; actual current consumption; quantitative timing and alignment acceptance thresholds. Do not invent final values or replace this list with assumptions that these items are complete.

Project references: `ECED4402_CubeSat_Design_Context_2026-11-29.md`, `CubeSat_Nucleo_Shield.pdf` rev. 0.1, `CubeSat_BOM.xlsx`, and the bundled FreeRTOS/HAL source. Hardware references are available in the project materials; they are not assumed to be committed to the firmware repository. The older crane project and 2024/25 call are not authoritative for CubeSat-specific deliverables; use the team's confirmed requirements above.

## 8. MPU-9250 bring-up with MotionDriver 6.12

This optional sensor build supports IMU feedback for FR-06 and FR-08 and a freshness check for a future FR-10 consumer. The sensor task runs independently of mode selection during bench bring-up. The verification matrix still requires demonstration evidence.

Point CMake to the `core/driver/eMPL` directory from the STM32F4 example in a local MotionDriver 6.12 package. The directory contains `inv_mpu.c`, `inv_mpu.h`, `inv_mpu_dmp_motion_driver.c`, `inv_mpu_dmp_motion_driver.h`, `dmpKey.h` and `dmpmap.h`. Keep the package and its license outside tracked project files. The port builds the vendor driver as C11 and supplies STM32 HAL and FreeRTOS hooks from C++23. The DMP image comes from the vendor driver's C source. Six-axis operation uses the MPU-9250's MPU-6500 motion core with the compass disabled and needs only the driver layer. [InvenSense developer hub](https://www.invensense.tdk.com/en-us/developers) · [MotionDriver 6.12 porting guide](https://usermanual.wiki/Document/App20Note20320Motion20Driver2061220Porting20Guide.1249348393.pdf)

The Debug and Release cross-builds were checked with the modm-io MotionDriver 6.12 reference. Its driver directory is `eMD/driver/eMPL`. [Reference revision](https://github.com/modm-io/Invensense-eMD/tree/30cb6f81a4cf619909a5e4ba68171e086c82f961)

```powershell
$emd = 'C:/path/to/motion_driver_6.12/arm/STM32F4_MD6/Projects/eMD6/core/driver/eMPL'
cmake --preset Release -B build/imu-dmp-release "-DCUBESAT_MOTION_DRIVER_DIR:PATH=$emd" -DCUBESAT_IMU_DMP=ON
cmake --build build/imu-dmp-release

cmake --preset Release -B build/imu-raw-release "-DCUBESAT_MOTION_DRIVER_DIR:PATH=$emd" -DCUBESAT_IMU_DMP=OFF
cmake --build build/imu-raw-release
```

The two output directories each contain `cubesat-rtos.elf`. A preset configured with an empty `CUBESAT_MOTION_DRIVER_DIR` builds the controller link test without starting the IMU task.

- I2C1 runs at 400 kHz on PB8/PB9 with external pull-ups to 3.3 V. PC6 takes the MPU's active-high data-ready pulse at EXTI priority 5. Check the module's power, pull-ups, INT wiring and common ground. The driver probes addresses `0x68` and `0x69` for an MPU-9250 `WHO_AM_I` of `0x71`. [MPU-9250 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/RM-MPU-9250A-00-v1.6.pdf)
- The sensor task owns I2C1 and the legacy driver's global state. It uses 384 stack words at priority 26 and sleeps on a direct notification carrying the latest PC6 interrupt time. It services up to four FIFO packets per wake and publishes the newest complete packet to a static, single-slot queue. `imu::ReadLatest()` rejects frames aged 60 ms or more from the interrupt, including across tick wraparound. Missing interrupts, excessive backlog, bad packets or I2C errors clear the queue and trigger reinitialization after one second. The HAL uses bounded synchronous I2C transfers. Confirm stack margin and task timing on hardware.
- Both builds target 50 FIFO frames per second and publish accelerometer and raw gyro counts in sensor axes. The DMP build also publishes a WXYZ quaternion in signed Q30 and enables the DMP's stationary gyro bias calibration for fusion. The raw gyro counts still need a measured zero-rate bias and a verified body-axis mapping for control. At the configured full scales, 16,384 counts represent 1 g and nominally 16.4 counts represent 1 deg/s. The six-axis quaternion estimates tilt and relative orientation. Yaw can drift without an external reference.

Open the Nucleo's USART2 virtual COM port at 115200 baud, 8N1. The heartbeat task prints the latest frame every 500 ms with a frame sequence, data-ready timestamp, accelerometer and gyro counts, and quaternion fields. The raw build prints zeros in the quaternion fields. With the board still, check for about 25 new frames per line, an acceleration magnitude near 1 g, near-zero gyro rates and a DMP quaternion norm near one after dividing each component by `2^30`. Rotate by a known angle to check axes and sign. Keep actuator power disconnected and interrupt IMU data to confirm `IMU waiting for a fresh frame` appears and valid samples resume when the connection returns.

For the performance decision, compare both builds at the same 50 Hz output rate. Measure STM32 time spent servicing frames, data-ready-to-publication latency, frame losses, and stationary drift over the same motion and temperature conditions. For an orientation comparison, include the cost of the intended host fusion algorithm in the raw build measurement. A raw FIFO frame carries 12 bytes and the DMP frame carries 32. The DMP offloads quaternion fusion while adding I2C traffic. Yaw damping can use the bias-corrected gyro rate directly, and LDR balance provides the solar pointing reference.

## 9. Communications review follow-ups

The communications review findings and their status are recorded below. Hardware verification is pending, and the demonstration matrix still requires recorded evidence. [PR #1](https://github.com/justincmiller/cubesat/pull/1)

- **P1 — Buffer ground-station console input.** USART2 reads one byte at a time with a zero timeout. The console task delays for 20 ms between passes, and printing also delays reads. At 115200 baud, back-to-back 8N1 bytes arrive about 87 µs apart, so pasted commands can overrun the receiver. Use interrupt-driven reception with a bounded buffer. On hardware, verify that pasted `ping` and `mode 2` commands arrive intact while live telemetry is printing. [Console receive loop](../GroundStation/Src/ground_station.cpp#L380)
- **P2 — Measure inter-byte gaps at reception.** The transport timestamps bytes when the task dequeues them. In a host test, a buffered command with a 40 ms gap passed the configured 25 ms frame timeout. Preserve arrival timing through the receive buffer. Add a regression test that rejects the delayed frame and accepts the next complete frame. [UART frame processing](../communications/Src/CubeSatLink_uart.cpp#L142)
- **P2 — Gate simulated manual control by mode.** The `Controller` now accepts `ManualCtrl` only in Manual and clears simulated setpoints on mode changes and command expiry. Host tests cover startup, mode changes, stale commands and clock wraparound. Bench verification remains pending for FR-01 through FR-04. [Controller class](../Controller/Src/Controller.cpp) · [Host tests](../tests/controller_modes.cpp)
- **P3 — Specify telemetry bytes explicitly.** The ARM build sends an 18-byte `TelemetryPayload` with 17 bytes of fields and one padding byte after `mode`. Define the existing offsets and little-endian field encoding, make the padding position a deterministic reserved byte, and check an exact frame fixture on the STM32 and client sides before ESP32 integration (FR-09). [Payload definition](../communications/Inc/CubeSatLink_defs.h#L35)
