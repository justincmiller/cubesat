# CubeSat project context

**ECED 4402 — Real-Time Systems | 2 December 2026**

This is a ground-based classroom prototype, not an operational spacecraft. The body rotates in yaw on a passive bearing-supported vertical shaft using an internal reaction wheel; two solar panels tilt on horizontal axes using positional servos. The objective is to acquire the dominant light source and orient the body and panels towards it. Indoor testing uses a lamp; LDR balance is a pointing proxy, not a direct measurement of generated solar power.

## 1. Current firmware baseline

The following describes the firmware source. On-target verification is pending.

- `Controller/Src/controller_task.cpp` runs the controller task at priority 24 with a 100 ms command and telemetry snapshot period. The task owns the `Controller` mode state and processes up to 16 queued commands per cycle. It toggles LD2 every second during idle link operation and reports optional IMU diagnostics every 500 ms. The task uses 256 stack words by default and 384 when IMU bring-up adds USART2 diagnostics.
- `Controller/Inc/controller_task.h` declares the C-compatible `Controller_Init()` function. `Core/Src/freertos.c` calls it inside `MX_FREERTOS_Init()`. `main.c` calls `osKernelInitialize()`, `MX_FREERTOS_Init()`, then `osKernelStart()`. `Controller/Inc/Controller.hpp` declares the C++ class.
- CMake target `cubesat-rtos`; C11 generated code and C++23 application code; Debug, Release and GroundStation Ninja presets, ARM GNU hard-float Cortex-M4 toolchain, no C++ exceptions or RTTI. Output normally `build/Debug/cubesat-rtos.elf`.
- CubeMX initializes GPIO, USART2, I2C1 and USART1. TIM11 provides the HAL timebase. USART2 is the controller IMU diagnostic port or the ground station console, depending on the build. ADC1 light acquisition is implemented (section 10); on-target ADC verification, servo PWM implementation and actuator bring-up remain pending. Wheel PWM is implemented in section 12.
- Both roles use cubeSatLink on USART1 (PA9 TX, PA10 RX, 115200 baud, 8N1, no hardware flow control, IRQ priority 5). This is also the intended ESP32 interface. For a two-Nucleo bench test, build the second board with the GroundStation preset, cross TX and RX, and connect ground. The link-test controller accepts mode commands and returns simulated telemetry as a step towards FR-01, FR-05 and FR-09. Manual yaw is connected to the wheel task (section 13); servo control, automatic tracking, ESP32 integration and on-target verification remain pending.
- `Core/Inc/FreeRTOSConfig.h`: FreeRTOS 10.3.1 configuration, 1 kHz tick, preemption enabled, 56 priorities, heap_4 with 32 KiB heap, static and dynamic allocation supported, timers enabled (priority 2), stack-overflow checking level 2, malloc-failure hook and stack high-water API enabled. NVIC library syscall threshold is 5 (numerically lower IRQ priorities must not call RTOS APIs). Wheel outputs are disabled by the fatal-error paths described in section 12. Servo safety and on-target fault-path verification remain pending. Verify floating-point context handling against the bundled ARM_CM4F port before relying on floating-point control across tasks.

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

- **Sleep and wake (FR-01, FR-04, FR-05, FR-09).** The controller starts in Hibernation, which implements Sleep on the bench. The ground-station commands are `mode 0` for Safe, `mode 1` for Auto, `mode 2` for Manual and `mode 3` for Hibernation. cubeSatLink answers Ping in every mode. The nominal telemetry interval is 1 s in Hibernation and Safe and 200 ms in Manual and Auto. The optional IMU bring-up task and USART2 diagnostics still run independently for bench testing.
- **Panel manual command lifetime (FR-01 through FR-04, FR-10).** Wait for Manual to appear in telemetry before sending `ctrl <arg0> <arg1>`. A `ManualCtrl` command must be decoded after entry into Manual. Real mode changes clear the simulated pitch and roll setpoints. The provisional command timeout is 500 ms from decode and the controller checks expiry on each 100 ms cycle. The values remain simulated fields pending calibrated actuator limits and drivers.
- **Automatic selection (FR-01, FR-06 through FR-09).** The controller reports Automatic mode as Auto in telemetry and rejects manual commands in that mode. Light acquisition, tracking, and panel positioning require the LDR and actuator integration. Auto currently produces no tracking requests. ManualYaw in Manual can request wheel output (section 13).

## 4. Proposed FreeRTOS architecture

Extend the existing `Controller/` layout rather than introducing a parallel application framework. Separate drivers, pure control logic and task entry functions as complexity warrants. Suggested initial task parameters (not measured deadlines or final priorities):

| Task | Activation | Native priority | Initial stack (32-bit words) | Ownership |
|---|---|---:|---:|---|
| Supervisor | Command/fault event or 50 ms timeout | 28 | 256 | Mode, enable policy, fault recovery |
| Sensors | 20 ms active (50 Hz), blocked/reduced in Sleep | 26 | 384 | ADC, I2C IMU, sensor validity/timestamps |
| Yaw control | 20 ms active; blocked in Sleep | 25 | 384 | Wheel driver and yaw control |
| Panel control | 100 ms active; blocked in Sleep | 24 | 256 | Servo outputs and panel position targets |
| Communication | UART events; telemetry at 200 ms active, reduced in Sleep | 23 | 512 | ESP32 protocol, RX/TX |

These task priorities fit the existing 56-level configuration and exceed the timer-service priority of 2. Reassess if timer callbacks become time-critical. Higher FreeRTOS task priority numbers mean greater scheduling priority; NVIC priority numbering is reversed. validate periods and worst-case execution times; do not infer schedulability merely from the table. Hardware PWM runs continuously at its configured frequency independently of task activation periods.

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
| FR-05 | The system shall respond to a valid activation command while in Sleep. | send activation command without reset or reflash; verify requested active mode and ability to accept a subsequent command. | Not tested | — |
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
- The sensor task owns I2C1 and the legacy driver's global state. It uses 384 stack words at priority 26 and sleeps on a direct notification carrying the latest PC6 interrupt time. It services up to four FIFO packets per wake and publishes the newest complete packet to a static, single-slot queue. `imu::readLatest()` rejects frames aged 60 ms or more from the interrupt, including across tick wraparound. Missing interrupts, excessive backlog, bad packets or I2C errors clear the queue and trigger reinitialization after one second. The HAL uses bounded synchronous I2C transfers. Confirm stack margin and task timing on hardware.
- Both builds target 50 FIFO frames per second and publish accelerometer and raw gyro counts in sensor axes. The DMP build also publishes a WXYZ quaternion in signed Q30 and enables the DMP's stationary gyro bias calibration for fusion. The raw gyro counts still need a measured zero-rate bias and a verified body-axis mapping for control. At the configured full scales, 16,384 counts represent 1 g and nominally 16.4 counts represent 1 deg/s. The six-axis quaternion estimates tilt and relative orientation. Yaw can drift without an external reference.

Open the Nucleo's USART2 virtual COM port at 115200 baud, 8N1. The heartbeat task prints the latest frame every 500 ms with a frame sequence, data-ready timestamp, accelerometer and gyro counts, and quaternion fields. The raw build prints zeros in the quaternion fields. With the board still, check for about 25 new frames per line, an acceleration magnitude near 1 g, near-zero gyro rates and a DMP quaternion norm near one after dividing each component by `2^30`. Rotate by a known angle to check axes and sign. Keep actuator power disconnected and interrupt IMU data to confirm `IMU waiting for a fresh frame` appears and valid samples resume when the connection returns.

For the performance decision, compare both builds at the same 50 Hz output rate. Measure STM32 time spent servicing frames, data-ready-to-publication latency, frame losses, and stationary drift over the same motion and temperature conditions. For an orientation comparison, include the cost of the intended host fusion algorithm in the raw build measurement. A raw FIFO frame carries 12 bytes and the DMP frame carries 32. The DMP offloads quaternion fusion while adding I2C traffic. Yaw damping can use the bias-corrected gyro rate directly, and LDR balance provides the solar pointing reference.

## 9. Communications review follow-ups

The communications review findings and their status are recorded below. Hardware verification is pending, and the demonstration matrix still requires recorded evidence. [PR #1](https://github.com/justincmiller/cubesat/pull/1)

- **P1 — Buffer ground-station console input.** The USART2 console uses interrupt-driven reception at 115200 baud, 8N1 and IRQ priority 5. A static queue holds 512 bytes of input with loss markers. The console task drains up to 128 bytes per 20 ms cycle and discards lines affected by UART errors, queue overflow or excessive length. Host tests with simulated UART and FreeRTOS calls covered pasting during output, CRLF, receive loss and recovery. On hardware, paste `ping` and `mode 2` together while live telemetry is printing. Verify the Ping acknowledgement and reported Manual mode, then check Auto, Hibernation and wake separately (FR-01, FR-05, FR-09). [GroundStation console](../GroundStation/Src/ground_station.cpp)
- **P2 — Measure inter-byte gaps at reception.** The transport timestamps bytes when the task dequeues them. In a host test, a buffered command with a 40 ms gap passed the configured 25 ms frame timeout. Preserve arrival timing through the receive buffer. Add a regression test that rejects the delayed frame and accepts the next complete frame. [UART frame processing](../communications/Src/CubeSatLink_uart.cpp#L142)
- **P2 — Gate simulated manual control by mode.** The `Controller` now accepts `ManualCtrl` only in Manual and clears simulated setpoints on mode changes and command expiry. Host tests cover startup, mode changes, stale commands and clock wraparound. Bench verification remains pending for FR-01 through FR-04. [Controller class](../Controller/Src/Controller.cpp) · [Host tests](../tests/controller_modes.cpp)
- **P3 — Specify telemetry bytes explicitly.** The ARM build sends an 18-byte `TelemetryPayload` with 17 bytes of fields and one padding byte after `mode`. Define the existing offsets and little-endian field encoding, make the padding position a deterministic reserved byte, and check an exact frame fixture on the STM32 and client sides before ESP32 integration (FR-09). [Payload definition](../communications/Inc/CubeSatLink_defs.h#L35)

## 10. Light detection module

Implemented as support for FR-06, FR-07 and FR-08 (direction inputs), FR-09 (front readings), FR-04/05 (suspend/resume), and FR-10 (freshness API). This does not implement automatic motion or establish any requirement as passed. All demonstration matrix entries remain Not tested pending recorded hardware evidence.

- `light::init()` creates a static 384-word task at native priority 26, a static one-frame overwrite queue, and a binary wake semaphore before the existing scheduler starts. The task exclusively owns ADC1 and its DMA buffer. Manual and Auto request 20 ms periodic scans; Safe and Hibernation suspend conversions. The controller remains the sole mode owner. A transition invalidates the queue immediately; a generation check discards any scan spanning a transition. An already running scan can finish within its bounded wait before sleep. No actuator outputs are added.
- ADC1 uses 12-bit samples, APB2/4 (21 MHz at the current clock), 480-cycle sampling, software-triggered eight-rank scans, and normal DMA2 stream 0/channel 0 with halfword transfers. Rank order is UL PA0/IN0, UR PA1/IN1, LL PA4/IN4, LR PB0/IN8, left PC2/IN12, right PC3/IN13, rear PB1/IN9, top PC4/IN14. PC4 is reserved and scanned even when the top LDR is absent; its result is ignored by default. Set `-DCUBESAT_LIGHT_TOP=ON` only when installed. TIM11 and the existing UART/I2C assignments are preserved.
- ADC and DMA interrupts use priority 5 and notify the owning task using ISR-safe APIs. Acquisition waits at most 5 ms; failures stop DMA, clear the published frame, reset filtering, and retry on the next period. Task wake uses a separate semaphore so mode wake events cannot masquerade as ADC completion. No runtime allocation is used by the light module.
- Samples carry scan-start HAL milliseconds, sequence, presence mask, raw counts and processed estimates. `readLatest()` copies without blocking and clears its output when inactive, missing, invalid or aged 60 ms or more, using unsigned subtraction across tick wrap. Consumers must call it each control cycle and require `estimate.frontUsable` for front tracking; low light is distinct from an invalid acquisition. ADC rail values are accepted: a completed scan cannot diagnose every disconnected or shorted LDR.
- `LightProcessor` is independent of HAL/RTOS and uses integer arithmetic. Calibration subtracts offset counts, applies Q12 gain, and clamps to 0?4095. Filtering uses a quarter-step update seeded by the first reading after reset. Horizontal/vertical errors are signed permille, positive right/up. Coarse direction compares the front average with left/right/rear; exact ties prefer front, then left, right, rear. Default calibration is identity and minimum usable illumination is provisionally 100 average counts. These settings, signs, geometry and channel gains require bench calibration; errors are not measured source angles or panel feedback.
- Existing front telemetry fields now contain raw UL/UR/LL/LR counts rather than link counters, with zero on unavailable data. The existing protocol has no light-validity field, so remote zero readings cannot distinguish darkness from unavailable data. Local control must use the validity API. The simulated yaw counter is now zero; measured yaw remains unimplemented. No payload layout change is made.
- Added unmodified ADC HAL C/header files and the required LL header from the installed STM32Cube F4 v1.28.3 package. Root CMake registers application, ADC setup and HAL sources. `cubesat.ioc` records the scan/DMA mapping; `Core/Src/adc.c` supplies the matching configuration, initialized by the owning sensor task. CubeMX regeneration has not been run: review generated ADC/MSP/IRQ definitions and source registration for duplicates, and retain task-owned initialization if regenerating.

Software verification on 3 December 2026: Debug, Release and GroundStation configure/builds passed with the installed ARM GNU/CMake/Ninja toolchain. The light processor and existing controller-mode host executables passed using `g++ -std=c++23 -Wall -Wextra -Werror`. These checks do not exercise physical ADC/DMA timing or prove RTOS transition behavior on target.

Verification: host processor tests cover darkness, balanced and directional light, coarse selection, missing channels, invalid ADC ranges, filter reset/response, calibration clamping, optional top presence, and freshness boundaries including clock wrap. run from the repository root:

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc tests/light_processor.cpp Controller/Src/LightProcessor.cpp -o build/light_processor_tests.exe
./build/light_processor_tests.exe
```

Hardware verification remains pending. With actuator power disconnected, select Manual, illuminate/cover each front LDR separately and check the telemetry rank mapping and increasing counts. Inspect latest-sample estimates in the debugger while moving the lamp left/right/up/down and behind the body. Verify roughly 50 frames/s, DMA completion within 5 ms, stack high-water margin, and coexistence with UART/IMU. Enter Hibernation and verify conversions cease, then wake and verify only a new sample becomes valid. Inject an ADC/DMA failure and verify invalidation and recovery; stop publication and verify rejection at 60 ms. Record measurements, calibrations and evidence before claiming FR compliance. No physical hardware tests or measured calibration results are recorded by this implementation.

## 11. Staggered high-current activity (no current sensor)

The default policy is command-driven, staggered actuator operation, per user direction. It allows one of the wheel, left servo or right servo movement activities at a time, then requires a provisional 100 ms gap after the owner confirms its output has stopped. There is no requirement for current measurements or a verified-current profile to obtain a default activity slot. No current sensor will be installed. This reduces actuator overlap but cannot detect overcurrent or prove that current remains below the Waveshare 5 V / 3 A rating. [Waveshare specification](https://www.waveshare.com/wiki/Solar_Power_Manager_%28D%29)

`PowerBudget` owns allocation policy and `power_guard` serializes task calls. Startup/Sleep permission is still off; Manual/Auto allow fresh requests. `requestStart(load)` returns Granted, Waiting (another activity or settling gap), or Denied (invalid configuration, permission, duplicate lease, or fault). `tryStart` remains a Boolean convenience. In the pure policy `confirmStopped(load, nowMs)` records release time; the task wrapper supplies HAL milliseconds. Only confirm after commanding verified disabled/holding outputs. Duplicate confirmations do not restart the gap. Status exposes policy and activity masks; `currentEstimateValid` is false in default staggered mode and `reservedMa == 0` means no estimate is available, not zero consumption.

The wheel task retains a Waiting request and tries at its regular 20 ms cycle until a slot is available, the original request expires, or mode/fault/emergency cancels it. Waiting does not reset its timestamp. Other future actuator owners must use the same API and their own bounded pending-request lifetime. Allocation is first successful request after release/gap; there is no FIFO or guaranteed fairness across owners. Servo drivers remain unimplemented, so physical servo staggering takes effect when they use this shared scheduler.

Each granted activity has a provisional 1000 ms maximum continuous duration by default. The existing timeout latch, retained reservations until confirmed stopped, Safe mode propagation and explicit recovery remain. Updating wheel requests cannot renew a running activity deadline. These timeouts and the 100 ms gap are proposed parameters, not measured electrical or mechanical limits. The gap is between activities, not proof of wheel standstill or zero servo holding current.

High-current and standing loads to account for during bench verification:

| Load | Scheduling limitation |
|---|---|
| Wheel / DRV8833 | Startup, stall and reversals may draw high current even at reduced PWM duty. The wheel slot excludes servo movement slots. |
| Both MG90S servos | Movement/startup should acquire separate slots. Holding torque can consume current even after movement completes, so staggered moves do not remove standing holding consumption. |
| ESP32 | Wi-Fi/Bluetooth activity, association and retries are autonomous. No ESP32 firmware or radio handshake is present here; STM32 UART traffic does not measure or control RF activity. Radio staggering needs cooperation from ESP32 firmware and is not implemented by this actuator scheduler. |
| STM32/Nucleo, sensors, regulators and other powered circuits | Remain standing loads. Their current is not removed by staggering actuators. |

UART diagnostics continue to count attempted frames/requested bytes and send-call total/maximum duration and busy state for telemetry/Ping. They remain local diagnostics, not RF airtime or current estimates; reception/wake are never blocked by actuator scheduling. Payload layout is unchanged.

An optional `Policy::CurrentBudget` retains the earlier current-allocation model for explicitly supplied verified supply-side upper bounds. Only that policy requires verified baseline, ESP32 and incremental actuator allowances and a ceiling below 3000 mA. It is not the default. ESP32 chip RF tables use 3.3 V chip conditions and do not provide a whole-board 5 V peak guarantee. The DRV8833 supports sense-resistor current regulation, but the actual breakout configuration remains unverified. [Espressif datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf) ? [TI DRV8833 datasheet](https://www.ti.com/lit/ds/symlink/drv8833.pdf)

This supports FR-04/05 and FR-10 safe-transition/input-lifetime behavior without changing acceptance criteria or matrix results. Host tests cover default admission, one-at-a-time exclusion, exact gap boundaries, duplicate confirmations, tick wrap, activity timeout, and optional current-budget validation/accounting. Wheel integration tests cover waiting, automatic start after release/gap, expiry while waiting, and cancellation. No physical current or scheduling measurements have been performed.

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc -Icommunications/Inc tests/power_budget.cpp Controller/Src/PowerBudget.cpp Controller/Src/Controller.cpp -o build/power_budget_tests.exe
./build/power_budget_tests.exe
```

## 12. Wheel driver and task API

Implemented support for FR-02 (electrical drive interface), FR-04/05 (inhibit/wake), and FR-10 (command freshness and activity limits). No requirement is marked passed: motor wiring, PWM signals, physical direction, current bounds, mechanical behavior, stop latency and task stack margin are unverified. ManualCtrl retains the existing simulated panel setpoints; ManualYaw now submits wheel requests (section 13). Automatic tracking remains unimplemented.

### Files and ownership

- `Controller/Inc/WheelDriver.hpp` and `Controller/Src/WheelDriver.cpp`: bounded hardware interface, `init`, `setDrive`, `disable`. The wheel task is the only normal writer. A signed duty describes electrical input direction, not a verified body rotation direction. Zero disables drive without active braking; the wheel can continue coasting.
- `Controller/Inc/wheel_task.h` and `Controller/Src/wheel_task.cpp`: task-only public API, a static latest-request queue and static 256-word task at priority 25. It runs every 20 ms using `vTaskDelayUntil` when permitted, and blocks on a notification when inhibited. No runtime allocation or busy-waiting. All request/status updates and final permission-check/output-write operations use the same short critical-section exclusion as power revocation. Callbacks, blocking HAL operations and waits are excluded from these sections.
- `Controller/Inc/WheelControl.hpp` and `Controller/Src/WheelControl.cpp`: pure validation, lifetime, ramp and reversal logic, separated from HAL and scheduling.
- `Core/Inc/wheel_safety.h`: C-compatible `Wheel_DisableOutputs()` for fatal, non-returning paths. It uses bounded register writes without RTOS/HAL calls. It drives PC7 low and disables the wheel timer output channels when clocked. `Error_Handler`, NMI/HardFault/MemManage/BusFault/UsageFault and the FreeRTOS malloc-failure/stack-overflow hooks invoke it before halting on controller builds. The fatal task paths inhibit scheduling before disabling outputs. This does not establish servo safety or protect against every MCU/clock/scheduler failure.

### Hardware configuration and enable gates

PB6 supports TIM4_CH1/AF2 and PB10 supports TIM2_CH3/AF1. The wheel reserves TIM4 and TIM2; neither timer may be shared with another owner. TIM3 remains reserved for panel servos and TIM11 remains the HAL timebase. [ST STM32F411 datasheet, alternate-function table](https://www.st.com/resource/en/datasheet/stm32f411re.pdf)

The `.ioc` and GPIO startup configure PB6/PB10 and PC7 as low outputs with pull-downs. The controller also disables the bridge immediately after HAL initialization, before peripheral initialization. `wheel::init()` now initializes the PWM backend for command-driven operation by default, using a provisional 250 permille (25%) maximum duty. Output channels and PC7 remain inactive until a fresh permitted request acquires an activity slot. Set `driver.enabled = false` to opt out explicitly. Startup remains Hibernation; enabling the backend does not start the motor.

Runtime timer/alternate-function setup is kept in `WheelDriver::init()`. A disabled configuration or invalid duty/timing/clock prevents drive. The driver checks for an 84 MHz APB1 timer clock, configures both timers for proposed 20 kHz PWM (prescaler 0, ARR 4199), and starts their counters with outputs disabled. CubeMX regeneration must preserve the GPIO-low startup and application-owned timer setup; do not add competing generated TIM2/TIM4 owners. The hardware mapping and 25% duty limit are implementation assumptions/proposals, not measured verification results. Verify polarity, PWM and mechanical limits on the bench.

The backend assumes PC7 drives active-high DRV8833 nSLEEP and PB6/PB10 drive the two inputs of the same bridge. Positive drive pulses PB6 with PB10 low; negative drive pulses PB10 with PB6 low. There is no active-brake command. The DRV8833 can take up to 1 ms to wake after nSLEEP rises; the driver does not busy-wait, and status describes commanded PWM, not evidence of immediate motor response. Verify the actual breakout polarity, input mapping and current-regulation hardware. [TI DRV8833 datasheet](https://www.ti.com/lit/ds/symlink/drv8833.pdf)

### API contract

1. Call `wheel::init(config)` exactly once in `Controller_Init()`, before scheduler startup. Default settings enable command-driven wheel operation with the shared staggered policy; no current profile is required. Review and tune the provisional wheel settings on the bench. Default timing proposals are a 50-permille ramp step per 20 ms cycle, a 100 ms disabled interval before electrical reversal, and a maximum request lifetime of 500 ms. These are implementation starting values, not calibrated or accepted motor limits.
2. The controller owns permission and a 32-bit mode generation. Each actual mode transition immediately calls `setPermission(false, new_generation)` to disable output, release its power reservation after disable, and clear queued/current requests. Manual/Auto then enable permission with the new generation; Safe/Hibernation keep it inhibited. Repeating the same mode preserves the current generation and does not cancel a valid request. Permission alone never starts motion.
3. `submit(Request{targetDutyPermille, issuedAtMs, validForMs, modeGeneration})` is nonblocking. Success means queued, not applied. Values must be within the configured duty/lifetime limits, fresh on the HAL millisecond clock, and match the permitted generation. Future timestamps are rejected by unsigned-age validation. The length-one mailbox overwrites a pending request with the latest submission. The task validates again before use and rejects older/equal-timestamp replacements of an active command. Use `getStatus().modeGeneration` when preparing a fresh request, and handle a false return. Do not convert existing pitch/roll fields to motor duty.
4. Nonzero targets ramp from the last applied duty. Reversal ramps to zero and holds drive disabled for the configured interval before ramping in the opposite electrical direction. The driver independently rejects a direct or premature reversal. A zero request, expiry, inhibited permission or fault disables immediately, bypassing ramp-down. Expiry is checked at the 20 ms task cadence; measured timing and scheduler latency remain to be established. Freshness and reversal timing use unsigned subtraction across millisecond wrap.
5. The task acquires a wheel power reservation before the first nonzero output and checks continuation each cycle. Replacing a request while driving cannot renew the power-activity deadline. A zero interval disables output before releasing the reservation. A Waiting result retains the fresh request for automatic admission after another load/gap completes; a Denied result discards it. A revoked reservation also disables drive and discards the request; a power timeout is latched as a wheel fault. The supervisor reports Safe within its next 100 ms cycle on a wheel/power fault. These periods are proposed software bounds, not measured worst-case stop times.
6. `emergencyDisable()` immediately disables drive and latches an Emergency fault under the same exclusion as task output writes. It clears pending/current requests, preventing a preempted task or rapid permission change from restarting old motion. It is task-only; fatal exception paths use the separate non-returning C kill. Neither API claims the wheel is physically stationary.
7. `getStatus()` returns a synchronized copy: state, hardware readiness, commanded duty, generation, fault reason, power denial and command expiry. Data is available locally; the wire payload is unchanged. `clearFault()` is supervisor-only and requires permission off, zero commanded output, and no power fault. Clear the power fault explicitly first where needed. Clearing faults does not enable permission or replay requests. No remote recovery command has been introduced.

### Software and bench verification

Host tests use synthetic settings and simulated HAL/RTOS behavior. They cover request bounds, future/stale times, clock wrap, ramp/reversal/zero requests, generation cancellation, emergency latching, explicit recovery, actual task/power-guard admission and release, no replay after permission denial/revocation, non-renewing power deadlines, and driver failure, plus staggered-slot waiting and expiry. Register-level driver tests check enabled-default/explicitly-disabled/invalid initialization, clock rejection, disabled output channels, sign-to-PWM mapping, duty ceilings, premature reversal and the fatal output kill. These tests do not validate hardware peripheral timing or real preemption.

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc tests/wheel_control.cpp Controller/Src/WheelControl.cpp -o build/wheel_control_tests.exe
./build/wheel_control_tests.exe
g++ -std=c++23 -Wall -Wextra -Werror -Itests/wheel_stubs -IController/Inc -Icommunications/Inc tests/wheel_task.cpp Controller/Src/WheelControl.cpp Controller/Src/PowerBudget.cpp Controller/Src/power_guard.cpp Controller/Src/Controller.cpp -o build/wheel_task_tests.exe
./build/wheel_task_tests.exe
g++ -std=c++23 -Wall -Wextra -Werror -Itests/wheel_driver_stubs -IController/Inc -ICore/Inc tests/wheel_driver.cpp Controller/Src/WheelDriver.cpp -o build/wheel_driver_tests.exe
./build/wheel_driver_tests.exe
```

Keep motor power disconnected for initial bench tests: confirm PC7/PB6/PB10 stay low at reset, verify no output starts without a request, then scope both PWM inputs and enable with default command-driven configuration. Simulate another actuator holding the shared slot and verify a fresh wheel request waits for release plus the gap. Check that exactly one input is pulsed, maximum duty is respected, reversal includes a disabled interval, and expiry/mode change/emergency disable cannot restart an old queued request. Inject controlled driver/power faults, verify Safe entry and explicit recovery, and verify fatal hooks disable output. Record task stack high-water margin and measured stop latency under UART/ADC/IMU load. Only then test a guarded wheel on a current-limited bench supply, establishing mechanical direction and safe limits. No physical tests have been performed by this implementation; demonstration matrix entries remain Not tested.

Software verification on 3 December 2026: Debug, Release and GroundStation builds passed. The wheel-control, wheel-task integration and wheel-driver register host tests passed with warnings treated as errors; the existing power-budget and controller-mode host tests also passed. `git diff --check` reported no whitespace errors. These are software results only.

Updated per user direction: command-driven defaults and staggered activity replace the former disabled-by-default policy. This is not evidence of measured current compliance.

Staggered-default verification: Debug, Release and GroundStation builds passed; power-budget, wheel-control, wheel-driver and wheel-task host tests passed. No hardware timing/current results are claimed.

## 13. Manual yaw commands and C++ naming

Manual yaw supports FR-02, FR-04/05 and FR-10 without changing demonstration acceptance criteria. The ground-station console now accepts `yaw <dutyPermille>` with an initial range of -250 to +250; `yaw 0` disables drive. First select `mode 2` and wait for Manual telemetry. The existing `ctrl` command and panel fields retain their behavior. The body rotation sign still requires physical verification.

`cubeSatLink::CmdId::ManualYaw` is 0x13, with reserved `arg0 == 0` and signed permille in `arg1`. The command payload layout and all earlier command IDs remain unchanged. Source field names are now `cmdId`, `pitchCdeg`, `rollCdeg`, `yawCdeg`, `ldrFront` and `busMv`; this naming refactor does not change their wire offsets or byte representation. Explicit portable telemetry serialization remains a separate outstanding task.

`Controller::readManualYaw(nowMs)` returns an optional `ManualYawSetpoint { dutyPermille, receivedAtMs, validForMs }`. Yaw is accepted only in Manual, with a decoded time after Manual entry, a fresh timestamp, zero reserved argument and bounded duty. Future, stale and out-of-order commands are rejected. A zero command with the same timestamp as the current yaw command is allowed so an explicit stop cannot be lost to millisecond timestamp granularity. Yaw and panel commands have independent 500 ms lifetimes; updating either does not refresh the other. Real mode changes and Safe entry clear yaw state. Repeating Manual does not renew command lifetime.

The controller task forwards each new yaw setpoint once via `wheel::submit`, preserving the original decode timestamp and using the current mode generation. The same-timestamp zero case is also forwarded. Waiting for the shared staggered activity slot never extends command lifetime. The 100 ms controller period adds command-dispatch latency, and the wheel task checks requests at its 20 ms cadence; actual latency remains unmeasured. The reported telemetry yaw angle remains zero because no measured yaw angle is available; requested duty is not reported as angle.

C++ audit: project-owned functions, namespaces, constants, parameters and fields in Controller, GroundStation, communications and host tests use lower camelCase. Private members use `m` plus an UpperCamel stem (for example `mManualYaw`), which forms a lower camelCase identifier. Types and enum labels retain UpperCamelCase. C linkage entry points/callbacks (including `Controller_Init`), HAL/FreeRTOS names, standard-library names and vendor integration symbols retain the required external spellings. File names and generated C/vendor sources retain their established naming. Future C++ additions should follow this convention.

Host tests cover manual-yaw validation and direction bounds, zero stop, stale/future/order checks, independent panel/yaw expiry, mode cancellation, clock wrap, protocol encode/decode, and forwarding through the actual wheel mailbox/power guard with original command expiry. No hardware results are claimed; the requirement matrix remains Not tested.

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc -Icommunications/Inc tests/manual_yaw.cpp Controller/Src/Controller.cpp communications/Src/CubeSatLink.cpp -o build/manual_yaw_tests.exe
./build/manual_yaw_tests.exe
```

Bench verification: select Manual, send positive and negative yaw requests separately, then zero; verify drive direction, ramp/reversal timing, stop response and 500 ms lifetime. Repeat while another actuator slot is occupied, verify expiry while waiting, and test transitions to Sleep/Auto/Safe. Observe actual wheel motion and output signals rather than relying on the yaw telemetry angle. Record evidence before marking FR-02 or FR-10 passed.

Manual-yaw/naming verification: Debug, Release, GroundStation and optional IMU DMP/raw builds passed. Eight host executables passed with warnings treated as errors: manual yaw/protocol, controller modes, wheel control, wheel driver, wheel task/power integration, power policy, light processing, and the ground-station console. The console tests also cover valid signed yaw, zero, malformed input and out-of-range values. On this host the console harness links the C++/GCC runtimes statically to avoid a conflicting runtime DLL on PATH:

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -static-libstdc++ -static-libgcc -Itests/console_stubs -IGroundStation/Inc -Icommunications/Inc tests/ground_station_console.cpp -o build/ground_station_console_tests.exe
./build/ground_station_console_tests.exe
```

No board was flashed and no hardware motion, current or timing tests were performed.
