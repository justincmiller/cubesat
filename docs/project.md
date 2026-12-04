# CubeSat project context

**ECED 4402 — Real-Time Systems | Group 11**

The [final presentation](ECED4402_Group11_Project-Presentation.pptx) supplies the current requirement IDs, performance targets and reported verification results. Section 5 records those results and their scope. The implementation sections describe the repository firmware.

This is a ground-based classroom prototype, not an operational spacecraft. The body rotates in yaw on a passive bearing-supported vertical shaft using an internal reaction wheel; two solar panels tilt on horizontal axes using positional servos. The objective is to acquire the dominant light source and orient the body and panels towards it. Indoor testing uses a lamp; LDR balance is a pointing proxy, not a direct measurement of generated solar power.

## 1. Current firmware baseline

The following describes the firmware source. Hardware verification beyond the presentation-reported mode selection and telemetry checks remains open.

- `Controller/Src/controller_task.cpp` runs the controller task at priority 24 with a 20 ms command/control period and a 100 ms telemetry snapshot period. The task owns the `Controller` mode state and processes up to 16 queued commands per cycle. It toggles LD2 every second during idle link operation and reports optional IMU USART2 diagnostics every 500 ms outside Auto. The task uses 384 stack words by default and 512 when IMU bring-up adds USART2 diagnostics; section 15 adds actuator snapshots and supervisor commands.
- `Controller/Inc/controller_task.h` declares the C-compatible `Controller_Init()` function. `Core/Src/freertos.c` calls it inside `MX_FREERTOS_Init()`. `main.c` calls `osKernelInitialize()`, `MX_FREERTOS_Init()`, then `osKernelStart()`. `Controller/Inc/Controller.hpp` declares the C++ class.
- CMake target `cubesat-rtos`; C11 generated code and C++23 application code; Debug, Release and GroundStation Ninja presets, ARM GNU hard-float Cortex-M4 toolchain, no C++ exceptions or RTTI. Output normally `build/Debug/cubesat-rtos.elf`.
- CubeMX initializes GPIO, USART2, I2C1, ADC1, DMA2 and USART6. TIM11 provides the HAL timebase. USART2 is the controller IMU diagnostic port or the ground station console, depending on the build. ADC1 light acquisition is implemented (section 10), wheel PWM in section 12, and manual panel PWM/control in section 14. On-target peripheral verification and actuator bring-up remain pending.
- Both roles use cubeSatLink on USART6 (PA11 TX, PA12 RX, AF8, J18 USART_EX on the Controller shield, 115200 baud, 8N1, no hardware flow control, IRQ priority 5) after J21 sheared off the shield. This is the STM32 interface for the ESP32 bridge. The presentation reports successful USART-to-Wi-Fi bridging. Both repository ESP32 builds forward CubeSatLink frames between UART2 and Wi-Fi UDP. For a two-Nucleo bench test, build the second board with the GroundStation preset, cross PA11/PA12 (USART6) TX and RX, and connect ground. Mode commands, manual yaw and manual panel targets are connected to the application tasks (sections 13/14). Telemetry carries eight raw LDR slots, zeroed when light data is unavailable. With a valid DMP quaternion in an IMU-enabled build, telemetry carries estimated pitch, roll and relative yaw. With IMU support disabled, legacy ManualCtrl can supply simulated pitch/roll and yaw is zero. Automatic yaw acquisition and on-request tracking diagnostics are implemented. Automatic panel tilt is implemented with provisional calibration. Stationary and moving-source verification remain open.
- `Core/Inc/FreeRTOSConfig.h`: FreeRTOS 10.3.1 configuration, 1 kHz tick, preemption enabled, 56 priorities, heap_4 with 32 KiB heap, static and dynamic allocation supported, timers enabled (priority 2), stack-overflow checking level 2, malloc-failure hook and stack high-water API enabled. NVIC library syscall threshold is 5 (numerically lower IRQ priorities must not call RTOS APIs). Fatal-error paths disable wheel and panel PWM outputs (sections 12/14); mechanical panel safety and on-target fault-path verification remain pending. Verify floating-point context handling against the bundled ARM_CM4F port before relying on floating-point control across tasks.

Source links: [CMakeLists.txt](https://github.com/justincmiller/cubesat/blob/main/CMakeLists.txt), [CMakePresets.json](https://github.com/justincmiller/cubesat/blob/main/CMakePresets.json), [controller_task.cpp](../Controller/Src/controller_task.cpp), [freertos.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/freertos.c), [main.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/main.c), [FreeRTOSConfig.h](https://github.com/justincmiller/cubesat/blob/main/Core/Inc/FreeRTOSConfig.h).

## 2. Hardware interface

Design basis: shield rev. 0.1 and consolidated CubeSat design context (29 November 2026). Confirm against as-built wiring and the CubeMX alternate-function configuration before enabling outputs. The same mapping applies to fallback perfboard wiring unless explicitly revised. Because J21 (USART1) sheared off the CubeSat shield, both the Controller and GroundStation use USART6 (PA11/TX/AF8, PA12/RX/AF8; J18 USART_EX on the Controller shield: pin 1 GND, pin 2 NUCLEO_3V3 left disconnected, pin 3 TX, pin 4 RX), while USART2 remains the text console / diagnostics port. Use the repository pin map when wiring this firmware.

| Device/signal | STM32 connection | Notes |
|---|---|---|
| Front LDR UL, UR, LL, LR | PA0 / ADC1_IN0, PA1 / IN1, PA4 / IN4, PB0 / IN8 | J7; fine light direction |
| Left, right, rear LDRs | PC2 / IN12, PC3 / IN13, PB1 / IN9 | J8–J10; coarse acquisition |
| Optional top LDR | PC4 / IN14 | J11; do not require if absent |
| MPU9250-series IMU | PB8 / I2C1_SCL, PB9 / I2C1_SDA; PC6 / IMU_INT | J6; verify module identity, address and axes |
| Left/right MG90S servos | PA6 / TIM3_CH1, PA7 / TIM3_CH2 | J12/J13; shared nominal 50 Hz PWM; calibrate centres, directions, pulse and travel limits |
| DRV8833 wheel inputs | PB6 / RW_IN1, PB10 / RW_IN2 | J14/J15; verify actual module mapping and PWM timer assignments |
| Wheel enable | PC7 / RW_ENABLE | 10 kÎ© pull-down; verify nSLEEP polarity and disable behaviour |
| Optional wheel speed | PA8 / RW_SPEED | J20; feedback sensor installation unconfirmed |
| ESP32 UART | PA11 / USART6_TX (AF8), PA12 / USART6_RX (AF8) | J18 (USART_EX) on Controller: pin 1 GND, pin 2 NUCLEO_3V3 disconnected (ESP32 powered separately), pin 3 TX, pin 4 RX; cross TX/RX at ESP32, 3.3 V logic. Both Controller and GroundStation use USART6. |

Slides 12 and 14–17 specify a 120 × 120 × 120 mm chassis, a rim-weighted reaction wheel, direct-drive coaxial panel servo couplers, and GL5539 LDRs with a shaded front quadrant array. The deck specifies a protected single-cell 3.6 V, 4,000 mAh battery rated for 10 A continuous discharge, a Waveshare MPPT power manager with 6–24 V solar input, and parallel panels with blocking diodes. The combined 4 W is the panel nameplate capacity.

LDR dividers use a 3.3 V supply and 10 kÎ© pull-downs; increasing light nominally increases ADC counts. The motor is the planned RF-500TB-14415 brushed DC motor and a DRV8833 driver. The intended power source is a single-cell battery with Waveshare Solar Power Manager (D), regulated 5 V / 3 A output; two 12 V / 2 W panels feed its solar input in parallel. Use a suitable regulated bench supply if needed. Do not assume the current budget is validated. There is no dedicated battery-current or solar-power measurement circuit in the shield. Test wheel retention, balance, guard, travel limits and power integrity before combined movement.

## 3. Operating modes

The three user-facing modes below are confirmed project intent. Startup and transition policies are proposed implementation decisions, subject to team review.

| Mode | Behaviour |
|---|---|
| Sleep / power saving | No autonomous or manual motion; disable wheel drive, keep servos in a verified safe non-moving condition, block or reduce sensing/control/telemetry activity. Keep ESP32 communication and the STM32 command reception path available for activation. |
| Manual | Accept validated user commands for yaw movement and panel position through ESP32. Do not run automatic tracking. Enforce travel/output limits and a manual-motion command timeout. |
| Automatic | Acquire the dominant light source using coarse LDRs; refine yaw alignment using the front array and IMU feedback as available. Tilt both panels towards the light using calibrated geometry, then maintain alignment and reacquire when needed. |

Recommended internal state: `Fault` (not a fourth user-facing mode), with safe outputs and explicit recovery. Proposed startup state: Sleep. A single supervisor owns the state machine; validated commands request transitions. On mode change cancel old commands, stop previous control outputs safely, and reset controller state. Require a fresh command or sensor frame before enabling movement. Reject invalid mode commands without changing state. On critical faults disable wheel drive and inhibit further commanded panel motion; distinguish disabling drive from the wheel physically stopping. A servo that holds a position may still draw current; do not assume disabling PWM safely holds or powers off a panel.

Sleep initially means application-level standby, not STM32 STOP/STANDBY. Do not disable the UART wake path or assume tickless idle alone reduces total board power. True low-power modes may be added only after verifying clock restoration, UART wake/reception, ESP32 availability and current reduction. Measure sleep versus active current if claiming a power saving.

The mode diagram on slide 22 shows startup into Automatic and fault transitions into Hibernate. Current firmware starts in Hibernation and uses Safe for latched actuator faults. Explicit mode selection enables Manual operation.

### Implemented bench mode handling

- **Sleep and wake (FR-01, FR-09, FR-10, FR-02).** The controller starts in Hibernation, which implements Sleep on the bench. The ground-station commands are `mode 0` for Safe, `mode 1` for Auto, `mode 2` for Manual and `mode 3` for Hibernation. cubeSatLink answers Ping in every mode. The nominal telemetry interval is 1 s in Hibernation and Safe and 200 ms in Manual and Auto. The optional IMU task still runs independently for bench testing. USART2 IMU logging is suppressed in Auto to avoid blocking the control cycle.
- **Panel manual command lifetime (FR-01, FR-04, FR-05, FR-09, FR-03).** Wait for Manual telemetry before sending `panel left <degrees>` or `panel right <degrees>` (section 14). Each panel has an independent 500 ms request lifetime from decode. Mode changes cancel pending movements; expiry stops advancing PWM targets and retains the last commanded position. `ctrl <arg0> <arg1>` retains legacy simulated pitch/roll behavior and does not drive servos.
- **Automatic selection (FR-01, FR-06, FR-07, FR-08, FR-02).** The controller reports Automatic mode as Auto in telemetry and rejects manual commands in that mode. Auto can request bounded wheel motion from fresh LDR estimates (section 16). After yaw alignment, Auto can request panel tilt from fresh front-array estimates (section 17). ManualYaw in Manual can request wheel output (section 13).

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

Slides 23–24 describe queues, timers and semaphores, and a conceptual split across communications, light detection, IMU, motor control and power management. In this checkout, queues carry commands and snapshots, semaphores and mutexes coordinate access, and task timing controls telemetry. The power guard arbitrates actuator activity without measuring current or battery capacity. Section 16 describes the implemented yaw acquisition. Section 17 describes the implemented panel tilt.

Initial algorithm: compute normalized front-array horizontal error `(R-L)/(R+L)` and vertical error `(U-D)/(U+D)`, with denominator/low-light guards and calibration. Use coarse sensors when the source is outside the front array's usable range. Establish sensor axes and motor reaction direction experimentally. A fixed body-mounted vertical light error estimates source elevation; it is not direct panel-angle feedback. Convert it to calibrated panel setpoints; account for mirrored servo mounting. Use bounded yaw torque commands, gyroscope damping, deadband, reversal/ramp limits and wheel saturation handling. Do not assume wheel speed is measured unless J20 feedback is installed. Without feedback, use conservative time/duty limits and identify the limitation; no indefinite drive or unsafe saturation recovery.

## 5. Final requirements, targets and verification

The [final presentation](ECED4402_Group11_Project-Presentation.pptx) defines the requirements on slides 8–11. This numbering supersedes the draft matrix. Draft FR-02/03/04/05/09/10 correspond to final FR-04/05/09/10/02/03 respectively. FR-01 and FR-06 through FR-08 retain their IDs.

| ID | Requirement | Verification coverage and status |
|---|---|---|
| FR-01 | Allow remote selection of Manual, Hibernate and Automatic. | VT-01 reports Pass for receiving a set-mode command and entering the correct mode. Tested modes and transition times are unspecified. |
| FR-02 | Report current operating mode and light-tracking status. | VT-02 reports Pass for receiving telemetry matching a known state. Tracking-status coverage remains open. |
| FR-03 | Inhibit unsafe wheel actuation on invalid or outdated inputs and prevent unintended reactivation. | No dedicated VT in the deck. Verify stale and invalid inputs, drive inhibition and fresh-command recovery. |
| FR-04 | In Manual, allow clockwise and counterclockwise body rotation and stopping. | VT-03 Waiting. Verify both directions and physical stop response. |
| FR-05 | In Manual, adjust both panels within permitted mechanical ranges. | VT-03 Waiting. Verify safe travel and actual positions of both panels. |
| FR-06 | In Automatic, find the dominant light direction and yaw towards it. | VT-06 Waiting. Verify acquisition from off-axis and settling within the yaw target. |
| FR-07 | In Automatic, tilt both panels towards the detected light source. | Software path implemented (section 17). VT-06 Waiting. Calibrate and verify both panels at a known lamp elevation. |
| FR-08 | In Automatic, detect light-source displacement and restore alignment. | Bounded yaw reacquisition implemented (section 16). VT-07 Waiting. Verify yaw recovery and resumed panel tilt after the source moves. |
| FR-09 | In Hibernate, inhibit commanded actuator motion and reduce nonessential activity while receiving activation commands. | VT-08 Waiting. The slide checks rejection of a manual command. Also verify reduced activity and continued command reception. |
| FR-10 | Activate the requested mode from Hibernate without reset. | No dedicated VT in the deck. Verify activation into each active mode with fresh commands. |

### Performance targets

| Parameter | Slide 12 target |
|---|---|
| Light acquisition rate | 50 Hz |
| Mode transition latency | <500 ms |
| Manual command timeout | 500 ms |
| Active / standby telemetry rate | 5 Hz / 1 Hz |
| Yaw alignment accuracy | ±10° |
| Light-angle estimation, yaw and pitch | ±5° |

Slide 12 also calls for at least three FreeRTOS services and four tasks on the STM32F411 platform. The targets above are presentation specifications. Measured performance and calibrated motion limits remain open.

### Presentation test record

| Test | Slide 26 success criterion | Reported result |
|---|---|---|
| VT-01 Mode selection | Receive the ground-station command and transition to the correct mode. | Pass |
| VT-02 Telemetry | Ground-station packets match a known system state. | Pass |
| VT-03 Motor control | Manual panel and yaw movements are smooth and stay within safe bounds. | Waiting |
| VT-04 LDR light acquisition | Estimate known light angles within 5% accuracy. | Waiting |
| VT-05 IMU orientation sensing | Measure known orientations within 5% accuracy. | Waiting |
| VT-06 Stationary light tracking | Orient towards a stationary source and come to rest. | Waiting |
| VT-07 Moving light tracking | Continue orienting towards a moving source. | Waiting |
| VT-08 Hibernation | Ignore a manual control command in Hibernate. | Waiting |

The presentation attributes the Waiting results to component deliveries and supplies no measurements or video timestamps for these tests. The percentage criteria for VT-04 and VT-05 lack a defined reference. Slide 12 separately specifies a ±5° light-angle target. Define the percentage reference with the team before scoring those tests.

## 6. Follow-up demonstration plan (proposed 18-minute allocation)

| Time budget | Activity | Requirements |
|---|---|---|
| 2 min | Explain prototype, architecture, setup and test conditions | — |
| 4 min | Manual mode: yaw in both directions, panel positions, telemetry | FR-01, FR-04, FR-05, FR-02 |
| 3 min | Enter Sleep, verify inactivity, activate without reset | FR-09, FR-10 |
| 6 min | Automatic acquisition, tilt and reacquisition | FR-06, FR-07, FR-08, FR-02 |
| 2 min | Controlled fault/timeout and safe response | FR-03 |
| 1 min | Review matrix and actual pass/fail results | All |

Allow the remaining 2 minutes for transitions or retests. Record actual measurements, video timestamps and Pass / Fail / Not tested in the matrix during the recording; explain any failure or omitted test. Do not claim an unmeasured timing, power or pointing result. Keep a copy of the final matrix with the demonstration submission. Capture RTOS task timing, stack high-water marks and heap usage if possible for technical documentation.

## 7. Implementation priorities and open decisions

1. Configure and independently test GPIO/PWM, ADC, IMU and ESP32 UART; preserve TIM11 HAL timebase and safe boot outputs.
2. Implement the supervisor, command protocol and Sleep/Manual transitions; establish bounded actuator drivers and safe timeout/fault handling before powered tests.
3. Verify sensor snapshots and stationary-lamp yaw acquisition, then integrate automatic panel positioning and validate reacquisition.
4. Integrate telemetry, test concurrent operation, measure task timing and memory, tune limits, finalize acceptance criteria and rehearse the demonstration.

Open items: actual hardware assembly and pin verification; repeatable end-to-end wireless verification and tracking status at the operator console; calibrated LDR geometry/thresholds, IMU axes/bias and servo travel; wheel speed sensing and safe saturation strategy; actual current consumption; quantitative timing and alignment acceptance thresholds. Do not invent final values or replace this list with assumptions that these items are complete.

Slide 28 identifies power characterization and longer-range operation as future considerations. The current firmware has no battery-capacity or supply-current measurement.

Project references: `ECED4402_CubeSat_Design_Context_2026-11-29.md`, `CubeSat_Nucleo_Shield.pdf` rev. 0.1, `CubeSat_BOM.xlsx`, and the bundled FreeRTOS/HAL source. Hardware references are available in the project materials; they are not assumed to be committed to the firmware repository. The older crane project and 2024/25 call are not authoritative for CubeSat-specific deliverables; use the team's confirmed requirements above.

## 8. MPU-9250 bring-up with MotionDriver 6.12

This optional sensor build supports IMU feedback for FR-06 and FR-08 and a freshness check for a future FR-03 consumer. The sensor task runs independently of mode selection during bench bring-up. The verification matrix still requires demonstration evidence.

Enable the optional IMU build by pointing CMake to `Middlewares/Third_Party/MotionDriver` in this checkout or to the `core/driver/eMPL` directory from a compatible local MotionDriver 6.12 package. The default cache value is empty. The directory contains `inv_mpu.c`, `inv_mpu.h`, `inv_mpu_dmp_motion_driver.c`, `inv_mpu_dmp_motion_driver.h`, `dmpKey.h` and `dmpmap.h`. Keep any separately downloaded package outside tracked project files. The port builds the vendor driver as C11 and supplies STM32 HAL and FreeRTOS hooks from C++23. The DMP image comes from the vendor driver's C source. Six-axis operation uses the MPU-9250's MPU-6500 motion core with the compass disabled and needs only the driver layer. [InvenSense developer hub](https://www.invensense.tdk.com/en-us/developers) · [MotionDriver 6.12 porting guide](https://usermanual.wiki/Document/App20Note20320Motion20Driver2061220Porting20Guide.1249348393.pdf)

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

- **P1 — Buffer ground-station console input.** The USART2 console uses interrupt-driven reception at 115200 baud, 8N1 and IRQ priority 5. A static queue holds 512 bytes of input with loss markers. The console task drains up to 128 bytes per 20 ms cycle and discards lines affected by UART errors, queue overflow or excessive length. Host tests with simulated UART and FreeRTOS calls covered pasting during output, CRLF, receive loss and recovery. On hardware, paste `ping` and `mode 2` together while live telemetry is printing. Verify the Ping acknowledgement and reported Manual mode, then check Auto, Hibernation and wake separately (FR-01, FR-10, FR-02). [GroundStation console](../GroundStation/Src/ground_station.cpp)
- **P2 (implemented) - Measure inter-byte gaps at reception.** The USART1 RX interrupt timestamps each byte with the FreeRTOS tick and queues up to 256 timestamped records. The existing 25 ms inter-byte timeout now uses arrival ticks, including when a task drains a buffered burst. Queue overflow or UART receive errors mark the next queued byte as a discontinuity so a partial frame cannot span a loss. The host regression rejects a 40 ms gap and accepts the next valid frame (FR-01, FR-03). On-target UART timing and wake checks remain open. [UART transport](../communications/Src/CubeSatLink_uart.cpp)
- **P2 — Gate simulated manual control by mode.** The `Controller` now accepts `ManualCtrl` only in Manual and clears simulated setpoints on mode changes and command expiry. Host tests cover startup, mode changes, stale commands and clock wraparound. Bench verification remains pending for FR-01, FR-04, FR-05, FR-09. [Controller class](../Controller/Src/Controller.cpp) · [Host tests](../tests/controller_modes.cpp)
- **P3 (implemented) - Specify telemetry bytes explicitly.** CubeSatLink type `0x01` uses the existing 24-byte, eight-LDR layout. Byte 0 is mode, byte 1 is reserved, bytes 2–7 are signed little-endian pitch, roll and yaw in centidegrees, and bytes 8–23 are eight unsigned little-endian ADC counts in rank order. The controller emits zero for the reserved byte. The ground station ignores it for compatibility with older 24-byte senders and rejects other lengths. The ESP32 bridges forward the frame unchanged. Host tests exercise the controller TX and ground-station RX paths against fixed bytes (FR-02). Wireless verification remains open. [Telemetry codec](../communications/Src/Telemetry.cpp)

## 10. Light detection module

Implemented as support for FR-06, FR-07 and FR-08 (direction inputs), FR-02 (front readings), FR-09, FR-10 (suspend/resume), and FR-03 (freshness API). Section 16 uses these estimates for automatic yaw. Light-angle accuracy remains Waiting (VT-04).

- `light::init()` creates a static 384-word task at native priority 26, a static one-frame overwrite queue, and a binary wake semaphore before the existing scheduler starts. The task exclusively owns ADC1 and its DMA buffer. Manual and Auto request 20 ms periodic scans; Safe and Hibernation suspend conversions. The controller remains the sole mode owner. A transition invalidates the queue immediately; a generation check discards any scan spanning a transition. An already running scan can finish within its bounded wait before sleep. No actuator outputs are added.
- ADC1 uses 12-bit samples, APB2/4 (21 MHz at the current clock), 480-cycle sampling, software-triggered eight-rank scans, and normal DMA2 stream 0/channel 0 with halfword transfers. Rank order is UL PA0/IN0, UR PA1/IN1, LL PA4/IN4, LR PB0/IN8, left PC2/IN12, right PC3/IN13, rear PB1/IN9, top PC4/IN14. PC4 is reserved and scanned even when the top LDR is absent; its result is ignored by default. Set `-DCUBESAT_LIGHT_TOP=ON` only when installed. TIM11 and the existing UART/I2C assignments are preserved.
- ADC and DMA interrupts use priority 5 and notify the owning task using ISR-safe APIs. Acquisition waits at most 5 ms; failures stop DMA, clear the published frame, reset filtering, and retry on the next period. Task wake uses a separate semaphore so mode wake events cannot masquerade as ADC completion. No runtime allocation is used by the light module.
- Samples carry scan-start HAL milliseconds, sequence, presence mask, raw counts and processed estimates. `readLatest()` copies without blocking and clears its output when inactive, missing, invalid or aged 60 ms or more, using unsigned subtraction across tick wrap. Consumers must call it each control cycle and require `estimate.frontUsable` for front tracking; low light is distinct from an invalid acquisition. ADC rail values are accepted: a completed scan cannot diagnose every disconnected or shorted LDR.
- `LightProcessor` is independent of HAL/RTOS and uses integer arithmetic. Calibration subtracts offset counts, applies Q12 gain, and clamps to 0?4095. Filtering uses a quarter-step update seeded by the first reading after reset. Horizontal/vertical errors are signed permille, positive right/up. Coarse direction compares the front average with left/right/rear; exact ties prefer front, then left, right, rear. Default calibration is identity and minimum usable illumination is provisionally 100 average counts. These settings, signs, geometry and channel gains require bench calibration; errors are not measured source angles or panel feedback.
- The telemetry array contains raw LDR counts with zero on unavailable data. The eight telemetry slots follow the ADC rank order, including the optional top input. The existing protocol has no light-validity field, so remote zero readings cannot distinguish darkness from unavailable data. Local control must use the validity API. The current eight-channel payload supersedes the earlier four-channel layout.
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

The wheel task retains a Waiting request and tries at its regular 20 ms cycle until a slot is available, the original request expires, or mode/fault/emergency cancels it. Waiting does not reset its timestamp. The panel task now uses separate LeftServo/RightServo slots and independent bounded pending requests (section 14). Allocation is first successful request after release/gap; there is no FIFO or guaranteed fairness across task owners. Physical servo settling and holding current remain unverified.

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

This supports FR-09, FR-10 and FR-03 safe-transition/input-lifetime behavior without changing acceptance criteria or matrix results. Host tests cover default admission, one-at-a-time exclusion, exact gap boundaries, duplicate confirmations, tick wrap, activity timeout, and optional current-budget validation/accounting. Wheel integration tests cover waiting, automatic start after release/gap, expiry while waiting, and cancellation. No physical current or scheduling measurements have been performed.

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc -Icommunications/Inc tests/power_budget.cpp Controller/Src/PowerBudget.cpp Controller/Src/Controller.cpp -o build/power_budget_tests.exe
./build/power_budget_tests.exe
```

## 12. Wheel driver and task API

Implemented support for FR-04 (electrical drive interface), FR-09, FR-10 (inhibit/wake), and FR-03 (command freshness and activity limits). Wheel commissioning remains open: motor wiring, PWM signals, physical direction, current bounds, mechanical behavior, stop latency and task stack margin are unverified. ManualCtrl retains the existing simulated panel setpoints; ManualYaw now submits wheel requests (section 13). Section 16 adds bounded automatic yaw acquisition.

### Files and ownership

- `Controller/Inc/WheelDriver.hpp` and `Controller/Src/WheelDriver.cpp`: bounded hardware interface, `init`, `setDrive`, `disable`. The wheel task is the only normal writer. A signed duty describes electrical input direction, not a verified body rotation direction. Zero disables drive without active braking; the wheel can continue coasting.
- `Controller/Inc/wheel_task.h` and `Controller/Src/wheel_task.cpp`: task-only public API, a static latest-request queue and static 256-word task at priority 25. It runs every 20 ms using `vTaskDelayUntil` when permitted, and blocks on a notification when inhibited. No runtime allocation or busy-waiting. All request/status updates and final permission-check/output-write operations use the same short critical-section exclusion as power revocation. Callbacks, blocking HAL operations and waits are excluded from these sections.
- `Controller/Inc/WheelControl.hpp` and `Controller/Src/WheelControl.cpp`: pure validation, lifetime, ramp and reversal logic, separated from HAL and scheduling.
- `Core/Inc/wheel_safety.h`: C-compatible `Wheel_DisableOutputs()` for fatal, non-returning paths. It uses bounded register writes without RTOS/HAL calls. It drives PC7 low and disables the wheel timer output channels when clocked. `Error_Handler`, NMI/HardFault/MemManage/BusFault/UsageFault and the FreeRTOS malloc-failure/stack-overflow hooks invoke it before halting on controller builds. The fatal task paths inhibit scheduling before disabling outputs. This does not establish servo safety or protect against every MCU/clock/scheduler failure.

### Hardware configuration and enable gates

PB6 supports TIM4_CH1/AF2 and PB10 supports TIM2_CH3/AF1. The wheel reserves TIM4 and TIM2; neither timer may be shared with another owner. TIM3 remains reserved for panel servos and TIM11 remains the HAL timebase. [ST STM32F411 datasheet, alternate-function table](https://www.st.com/resource/en/datasheet/stm32f411re.pdf)

The `.ioc` and GPIO startup configure PB6/PB10 and PC7 as low outputs with pull-downs. The controller also disables the bridge immediately after HAL initialization, before peripheral initialization. The controller startup config enables command-driven wheel PWM with a provisional 1000 permille maximum duty. Output channels and PC7 remain inactive until a fresh permitted request acquires an activity slot. Set `driver.enabled = false` to opt out explicitly. Startup remains Hibernation.

Runtime timer/alternate-function setup is kept in `WheelDriver::init()`. A disabled configuration or invalid duty/timing/clock prevents drive. The driver checks for an 84 MHz APB1 timer clock, configures both timers for proposed 20 kHz PWM (prescaler 0, ARR 4199), and starts their counters with outputs disabled. CubeMX regeneration must preserve the GPIO-low startup and application-owned timer setup; do not add competing generated TIM2/TIM4 owners. The hardware mapping and 25% duty limit are implementation assumptions/proposals, not measured verification results. Verify polarity, PWM and mechanical limits on the bench.

The backend assumes PC7 drives active-high DRV8833 nSLEEP and PB6/PB10 drive the two inputs of the same bridge. Positive drive pulses PB6 with PB10 low; negative drive pulses PB10 with PB6 low. There is no active-brake command. The DRV8833 can take up to 1 ms to wake after nSLEEP rises; the driver does not busy-wait, and status describes commanded PWM, not evidence of immediate motor response. Verify the actual breakout polarity, input mapping and current-regulation hardware. [TI DRV8833 datasheet](https://www.ti.com/lit/ds/symlink/drv8833.pdf)

### API contract

1. Call `wheel::init(config)` exactly once in `Controller_Init()`, before scheduler startup. The controller enables command-driven operation with the shared staggered policy. Its provisional parameters include a 200-permille ramp-up step per 20 ms cycle, a 100 ms disabled interval before electrical reversal, and a maximum request lifetime of 500 ms.
2. The controller owns permission and a 32-bit mode generation. Each actual mode transition immediately calls `setPermission(false, new_generation)` to disable output, release its power reservation after disable, and clear queued/current requests. Manual/Auto then enable permission with the new generation; Safe/Hibernation keep it inhibited. Repeating the same mode preserves the current generation and does not cancel a valid request. Permission alone never starts motion.
3. `submit(Request{targetDutyPermille, issuedAtMs, validForMs, modeGeneration})` is nonblocking. Success means queued, not applied. Values must be within the configured duty/lifetime limits, fresh on the HAL millisecond clock, and match the permitted generation. Future timestamps are rejected by unsigned-age validation. The length-one mailbox overwrites a pending request with the latest submission. The task validates again before use and rejects older/equal-timestamp replacements of an active command. Use `getStatus().modeGeneration` when preparing a fresh request, and handle a false return. Do not convert existing pitch/roll fields to motor duty.
4. Nonzero targets ramp from the last applied duty. Reversal ramps to zero and holds drive disabled before ramping in the opposite direction. The driver independently rejects a direct or premature reversal. Manual yaw without IMU support uses a 10-permille-per-cycle ramp-down on zero duty or expiry. In an IMU-enabled build, the operator's drive ends on zero or expiry and the separate bounded settling phase can begin. Auto requests cut drive on expiry. Revoked permission and faults disable drive immediately in both modes. Expiry is checked at the 20 ms task cadence. Freshness and reversal timing use unsigned subtraction across millisecond wrap.
5. The task acquires a wheel power reservation before the first nonzero output and checks continuation each cycle. Replacing a request while driving cannot renew the power-activity deadline. A zero interval disables output before releasing the reservation. A Waiting result retains the fresh request for automatic admission after another load/gap completes; a Denied result discards it. A revoked reservation also disables drive and discards the request; a power timeout is latched as a wheel fault. The supervisor reports Safe within its next 20 ms cycle on a wheel/power fault. These periods are proposed software bounds, not measured worst-case stop times.
6. `emergencyDisable()` immediately disables drive and latches an Emergency fault under the same exclusion as task output writes. It clears pending/current requests, preventing a preempted task or rapid permission change from restarting old motion. It is task-only; fatal exception paths use the separate non-returning C kill. Neither API claims the wheel is physically stationary.
7. `getStatus()` returns a synchronized copy: state, hardware readiness, commanded duty, generation, fault reason, power denial and command expiry. The legacy telemetry payload is unchanged; section 15 adds an explicit actuator diagnostic reply. `clearFault()` is supervisor-only and requires permission off, zero commanded output, and no power fault. Clear the power fault explicitly first where needed. Clearing faults does not enable permission or replay requests. Section 15 adds supervisor-mediated remote recovery in Safe.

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

Keep motor power disconnected for initial bench tests: confirm PC7/PB6/PB10 stay low at reset, verify no output starts without a request, then scope both PWM inputs and enable with default command-driven configuration. Simulate another actuator holding the shared slot and verify a fresh wheel request waits for release plus the gap. Check that exactly one input is pulsed, maximum duty is respected, reversal includes a disabled interval, and expiry/mode change/emergency disable cannot restart an old queued request. Inject controlled driver/power faults, verify Safe entry and explicit recovery, and verify fatal hooks disable output. Record task stack high-water margin and measured stop latency under UART/ADC/IMU load. Only then test a guarded wheel on a current-limited bench supply, establishing mechanical direction and safe limits. Physical wheel tests remain Waiting (VT-03).

Software verification on 3 December 2026: Debug, Release and GroundStation builds passed. The wheel-control, wheel-task integration and wheel-driver register host tests passed with warnings treated as errors; the existing power-budget and controller-mode host tests also passed. `git diff --check` reported no whitespace errors. These are software results only.

Updated per user direction: command-driven defaults and staggered activity replace the former disabled-by-default policy. This is not evidence of measured current compliance.

Staggered-default verification: Debug, Release and GroundStation builds passed; power-budget, wheel-control, wheel-driver and wheel-task host tests passed. No hardware timing/current results are claimed.

## 13. Manual yaw commands and C++ naming

Manual yaw supports FR-04, FR-09, FR-10 and FR-03 without changing demonstration acceptance criteria. The ground-station console accepts `yaw <dutyPermille>` from -1000 to +1000. First select `mode 2` and wait for Manual telemetry. Send `yaw 0` for a controlled stop or `stop` to cut wheel drive immediately when processed. The body rotation sign still requires physical verification.

`cubeSatLink::CmdId::ManualYaw` is 0x13, with reserved `arg0 == 0` and signed permille in `arg1`. The command payload layout and all earlier command IDs remain unchanged. Source field names are now `cmdId`, `pitchCdeg`, `rollCdeg`, `yawCdeg`, `ldrFront` and the historical `busMv`; the naming refactor preserved the then-current layout. The later eight-LDR update removed `busMv` and changed the payload length. Section 9 documents the explicit encoding for the current layout.

`Controller::readManualYaw(nowMs)` returns an optional `ManualYawSetpoint { dutyPermille, receivedAtMs, validForMs }`. Yaw is accepted only in Manual, with a decoded time after Manual entry, a fresh timestamp, zero reserved argument and bounded duty. Future, stale and out-of-order commands are rejected. A zero command with the same timestamp as the current yaw command is allowed so an explicit stop cannot be lost to millisecond timestamp granularity. Yaw and panel commands have independent 500 ms lifetimes; updating either does not refresh the other. Real mode changes and Safe entry clear yaw state. Repeating Manual does not renew command lifetime.

The controller task forwards each new yaw setpoint once via `wheel::submit`, preserving the original decode timestamp and using the current mode generation. The same-timestamp zero case is also forwarded. Waiting for the shared staggered activity slot never extends command lifetime. The 20 ms controller period adds command-dispatch latency, and the wheel task checks requests at its 20 ms cadence; actual latency remains unmeasured. Telemetry yaw is zero unless a valid DMP orientation is available in the IMU-enabled build. Wheel duty is available through actuator diagnostics.

In IMU-enabled firmware, a nonzero command still sets wheel duty directly. After `yaw 0` or the 500 ms command timeout, a turn that reached PWM output can enter a provisional 400 ms settling window. The previous request is canceled. A post-stop gyro sample younger than 60 ms can command 750 permille against measured body yaw above 2 deg/s, subject to the existing wheel reversal and power gap. A fresh nonzero command takes precedence. Stale samples cut correction, and the wheel task enforces the window deadline independently. `stop`, emergency stop, and mode changes cancel the settling window. The settling loop uses yaw rate alone. It does not seek the lamp or hold an absolute heading.

C++ audit: project-owned functions, namespaces, constants, parameters and fields in Controller, GroundStation, communications and host tests use lower camelCase. Private members use `m` plus an UpperCamel stem (for example `mManualYaw`), which forms a lower camelCase identifier. Types and enum labels retain UpperCamelCase. C linkage entry points/callbacks (including `Controller_Init`), HAL/FreeRTOS names, standard-library names and vendor integration symbols retain the required external spellings. File names and generated C/vendor sources retain their established naming. Future C++ additions should follow this convention.

Host tests cover manual-yaw validation and direction bounds, zero stop, stale/future/order checks, independent panel/yaw expiry, mode cancellation, clock wrap, protocol encode/decode, and forwarding through the actual wheel mailbox/power guard with original command expiry. Physical yaw verification remains Waiting (VT-03).

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -IController/Inc -Icommunications/Inc tests/manual_yaw.cpp Controller/Src/Controller.cpp communications/Src/CubeSatLink.cpp -o build/manual_yaw_tests.exe
./build/manual_yaw_tests.exe
```

Bench verification: select Manual, send positive and negative yaw requests separately, then zero; verify drive direction, ramp/reversal timing, stop response and 500 ms lifetime. Repeat while another actuator slot is occupied, verify expiry while waiting, and test transitions to Sleep/Auto/Safe. Observe actual wheel motion and output signals rather than relying on the yaw telemetry angle. Record evidence before marking FR-04 or FR-03 passed.

For the gyro-assisted stop, confirm the gyro and motor signs as described in section 16 before powered tests. Compare peak reverse angle in both directions, using the same duty and turn duration each time. Test both `yaw 0` and command timeout, then cut a correction short with `stop`. Physical suppression remains unverified.

Manual-yaw/naming verification: Debug, Release, GroundStation and optional IMU DMP/raw builds passed. Eight host executables passed with warnings treated as errors: manual yaw/protocol, controller modes, wheel control, wheel driver, wheel task/power integration, power policy, light processing, and the ground-station console. The console tests also cover valid signed yaw, zero, malformed input and out-of-range values. On this host the console harness links the C++/GCC runtimes statically to avoid a conflicting runtime DLL on PATH:

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -static-libstdc++ -static-libgcc -Itests/console_stubs -IGroundStation/Inc -Icommunications/Inc tests/ground_station_console.cpp -o build/ground_station_console_tests.exe
./build/ground_station_console_tests.exe
```

No board was flashed and no hardware motion, current or timing tests were performed.


## 14. Manual panel control

Implemented software support for FR-05 (independent panel targets), FR-09, FR-10 (cancel and wake), and FR-03 (freshness, bounded outputs and activity timeout). VT-03 remains Waiting. No hardware was flashed or measured for this implementation.

### Commands and API

After `mode 2`, wait for Manual telemetry, then use `panel left 20` or `panel right -15`. Console angles are signed integer degrees relative to calibrated neutral, provisionally -45 through +45. `panel left 0` commands neutral; zero is a position, not a stop command. The new cubeSatLink `ManualPanel` ID is 0x14, `arg0` is 0 for left or 1 for right, and `arg1` is signed centidegrees. Existing IDs, packet layout and telemetry interpretation are unchanged; `ManualCtrl`/`ctrl` still updates only simulated pitch/roll. Panel status is available locally through `getStatus` and through the separate diagnostic reply in section 15; legacy telemetry is unchanged.

`panel_task.h` exposes `panels::init(config)`, `submit(Request)`, `setPermission(enabled, modeGeneration)`, `getStatus(panel)`, `emergencyDisable()` and `clearFault()`. A Request contains panel, targetAngleCdeg, issuedAtMs, validForMs and modeGeneration. Calls are task-only; submit is nonblocking and success means accepted, not physically reached. The supervisor supplies mode generations. Controller::readManualPanel returns the original decode timestamp/lifetime; forwarding never renews them. Each panel has a latest-target mailbox protected by the same critical section as permission and final output writes. No dynamic allocation is used. Expired, future, out-of-range, wrong-generation, duplicate and older commands are rejected. Mode transitions discard pending targets; repeated Manual does not renew a lifetime. Calibration bounds are checked again at the actuator boundary.

### Ownership and provisional parameters

- `PanelControl` is pure command, calibration and ramp logic; `PanelDriver` owns the TIM3 hardware interface; the single static panel task is the only normal PWM writer. Priority 24, 256 stack words, 20 ms `vTaskDelayUntil` cadence while permitted or settling. It blocks on notification when inhibited and no settling reservation remains. Mode notifications are emitted only when permission/generation changes.
- PA6/TIM3_CH1 and PA7/TIM3_CH2 use AF2 at 50 Hz, with an expected 84 MHz APB1 timer clock, prescaler 83 and ARR 19999. TIM3 is exclusively application-owned. TIM2/TIM4 wheel ownership and TIM11 timebase are unchanged. The .ioc and GPIO code reserve panel pins as low outputs with pull-downs at boot; runtime setup switches each pin to AF only for its first permitted command. No PWM starts on initialization or permission alone. Timer configuration uses HAL before scheduler startup; final PWM writes are bounded register operations. Enabling a channel never issues a shared-counter update/reset that could disturb the other channel's holding pulse.
- Default calibration is -4500/0/+4500 centidegrees to 1000/1500/2000 microseconds, with the right panel reversed. Each channel supports asymmetric endpoints and its own neutral pulse. These are proposed values and mounting assumptions, not measurements. Accepted configuration is constrained to 500..2500 microseconds with strictly ordered pulse endpoints and angles spanning zero. The manual protocol envelope remains +/-4500 centidegrees, even if driver configuration permits wider travel.
- The first output has no measured or previously commanded position. It sends the requested calibrated pulse directly under a power slot; it does not assume the panel starts at neutral or claim a bounded initial mechanical speed. Later targets advance by at most 200 centidegrees per 20 ms cycle. Request lifetime is at most 500 ms from decode. Long ramps require fresh commands; commands must not keep one activity running beyond the shared provisional 1000 ms deadline.
- Each move acquires LeftServo or RightServo before changing/enabling PWM. The default policy excludes wheel and other panel movement. At the final PWM change, retain the slot for a provisional 200 ms settling interval before confirming holding and releasing it; the shared 100 ms gap follows release. Round-robin panel consideration does not guarantee fairness against the higher-priority wheel task. Servo holding current is a standing load, not covered by a movement slot.

### Cancellation and fault behavior

Normal expiry or mode change cancels pending target advancement and retains the last PWM pulse. A moving channel retains its slot until the settling interval after its last PWM change has elapsed, including across rapid Sleep/wake transitions. Inhibited tasks continue only as needed to drain this reservation, then block. Unstarted channels remain inactive. Retaining PWM may draw current and cannot establish physical stationarity, successful arrival, or a safe Sleep posture without mechanical verification. This implementation does not claim FR-09 passed.

Emergency disable, driver failure and power faults disable both panel channels and latch a fault. The controller enters Safe on its next 20 ms cycle. `clearFault()` requires permission off, no panel reservations, hardware readiness, and no power fault; clear the power fault explicitly first if needed. Recovery never restores old pulses or requests. Section 15 adds a supervisor-mediated `recover` command in Safe. Register-only `Panel_DisableOutputs()` is called alongside the wheel kill at early startup, Error_Handler, NMI/HardFault/MemManage/BusFault/UsageFault and FreeRTOS failure hooks. PWM disable drives PA6/PA7 low, but may remove holding torque: it is not servo power isolation or a guarantee against panel falling. It is distinct from the normal hold-last cancellation policy.

Status reports Disabled/Ready/Waiting/Moving/Holding/Fault, target and commanded centidegrees, PWM-active state, hardware readiness, generation, expiry, power denial and fault. Moving includes the assumed settling interval. Holding means command progression and settling time have completed, not measured position. No panel feedback sensor exists.

### Verification and bench checklist

Software verification on 3 December 2026: Debug, Release and GroundStation builds passed. All eleven host executables passed with warnings treated as errors: panel control/protocol, panel task/power integration, panel driver registers, controller modes, manual yaw/protocol, wheel control, wheel task/power integration, wheel driver registers, power policy, light processing and ground-station console. No board was flashed and no physical motion, current, PWM timing or RTOS latency results are claimed.

Host tests cover pure calibration and mirrored mapping, bounds, mode gating, independent lifetimes, ordering, wraparound, protocol round-trip, ramp/hold behavior, power-slot waiting/gaps, expiry while waiting, mode cancellation with retained settling reservation, emergency/no-replay recovery, non-renewing activity deadlines and driver failure. Register-stub tests inspect timer settings, inactive startup, channel mapping, no frame reset when enabling a second channel, clock/configuration rejection and fatal disable. These tests do not simulate real PWM waveforms, preemption or mechanical response.

Before powered movement, scope PA6/PA7 through reset and mode selection to confirm inactive startup, then verify 50 Hz pulses and individual channel enable using an unloaded/secured assembly. Establish actual neutral, endpoint pulses, mounting directions and panel travel limits. Check each servo independently before shared-wheel operation; measure required settling time and holding current. Demonstrate wheel/left/right staggering, waiting expiry, normal hold on timeout/Sleep, fresh-command wake and fault disable/recovery. Verify the panel cannot fall dangerously when PWM is removed. Record task stack margin, command latency and fault latency under UART/ADC/IMU load. Fix calibrated acceptance thresholds and record evidence against FR-03, FR-05, FR-09, FR-10 before marking any result passed.

Host commands (from repository root):

```powershell
g++ -std=c++23 -Wall -Wextra -Werror -static-libstdc++ -static-libgcc -IController/Inc -Icommunications/Inc tests/panel_control.cpp Controller/Src/PanelControl.cpp Controller/Src/Controller.cpp communications/Src/CubeSatLink.cpp -o build/panel_control_tests.exe
./build/panel_control_tests.exe

g++ -std=c++23 -Wall -Wextra -Werror -static-libstdc++ -static-libgcc -Itests/wheel_stubs -IController/Inc -Icommunications/Inc tests/panel_task.cpp Controller/Src/PanelControl.cpp Controller/Src/PowerBudget.cpp Controller/Src/power_guard.cpp Controller/Src/Controller.cpp -o build/panel_task_tests.exe
./build/panel_task_tests.exe

g++ -std=c++23 -Wall -Wextra -Werror -static-libstdc++ -static-libgcc -Itests/panel_driver_stubs -IController/Inc -ICore/Inc tests/panel_driver.cpp Controller/Src/PanelDriver.cpp Controller/Src/PanelControl.cpp -o build/panel_driver_tests.exe
./build/panel_driver_tests.exe
```


## 15. Actuator commissioning configuration, status and supervisor commands

Software support for FR-01, FR-04, FR-05 (mode-controlled manual motion), FR-09, FR-10 (cancellation and fresh wake), FR-02 (reported actuator state) and FR-03 (command cancellation, fault reporting and explicit recovery). Actuator commissioning evidence remains open in section 5. No calibration measurements have been supplied or invented.

### Configuration and ownership

`Controller/Src/ActuatorConfig.cpp` implements `actuators::calibratedConfig()`. It is the central firmware startup configuration for wheel limits/reversal/ramp/request lifetime, both panel pulse/angle mappings and directions, panel ramp/settling/request lifetime, and the shared staggered power policy/activity deadlines/gap. `Controller_Init()` passes it to the existing driver/task initialization APIs before the existing scheduler starts. The function name identifies the intended calibration source; its present values are explicitly PROVISIONAL and retain section 12/14 settings. Replace them with measured values and recorded evidence after independent bring-up. Configuration is fixed at startup and requires a rebuild to change; there is no runtime calibration editor.

`actuators::Supervisor` runs inside the existing controller task, with no additional task or scheduler. `Controller` remains the sole mode owner. The supervisor coordinates actuator permissions/generations, forwards fresh manual commands, checks faults, handles the new actions and publishes a synchronized aggregate snapshot every nominal 20 ms. `actuators::getStatus()` returns this last snapshot, including capturedAtMs and modeGeneration, rather than reading Controller state from another task. Hardware output writers remain the wheel/panel tasks with their existing emergency overrides. The controller uses 384 stack words, or 512 with IMU diagnostics, increased after compiler stack-usage inspection of the new call paths. These allocations still require on-target stack high-water verification.

### Console commands and cancellation

| Console | Command ID | Supervisor behavior |
|---|---|---|
| `status` | GetStatus / 0x18 | Request a diagnostic snapshot and a command result. Available in every mode, including after an emergency. |
| `stop` | StopMotion / 0x15 | Revoke permissions and advance the generation, cancel wheel/panel/legacy simulated targets, disable wheel drive, retain panel holding PWM and settling reservations. Keep the current mode. In Auto, send a fresh `mode 1` to rearm, then wait for a new light frame. |
| `estop` | EmergencyDisable / 0x16 | Cancel targets, immediately disable wheel/panel outputs when processed, latch emergency faults, and enter Safe. Wheel coast and loss of panel holding torque remain physical limitations. |
| `recover` | ClearFaults / 0x17 | Accept only in Safe with motion permission off, valid power configuration, no activity reservations, zero wheel output and ready hardware. Clear power faults first, then actuator faults; remain Safe. Healthy, non-faulted panel holding PWM may remain. A faulted panel must be disabled. |

Each new command uses the existing CommandPayload layout, with reserved arg0=0 and arg1=0. Invalid reserved arguments, future timestamps and commands aged 500 ms or more are rejected. Accepted stop/emergency/recovery actions create a processing-time barrier: commands decoded before or in the same millisecond as that barrier cannot later activate a mode or movement or perform recovery. Fresh stop/emergency actions and read-only status queries bypass this barrier while retaining normal freshness/argument checks. This preserves repeated same-tick emergency commands. Existing queue contents are not blindly replayed after recovery. A mode command alone cannot restore a cancelled target.

For recovery, wait for `estop` acceptance/Safe, send `recover`, wait for acceptance, select Manual with `mode 2`, wait for Manual telemetry, then issue new `yaw` or `panel` commands. Recovery is refused while a normal-stop panel reservation is settling. Fatal exception paths are non-returning and still require reset; `recover` cannot repair hardware initialization failure or invalid configuration. These are queued software commands; receive/dispatch/response latency and physical stop behavior remain unmeasured.

### Wire diagnostics (additive protocol)

Existing command IDs, telemetry and Ping Ack layouts are unchanged. New MsgType::ActuatorStatus=0x04 carries exactly 42 bytes with explicit little-endian integer serialization; version byte is 1. `ActuatorDiagnostics.hpp/.cpp` is shared by both firmware roles. No raw C++ struct padding, enum representation or bool is transmitted in this new message. Section 9 documents the telemetry encoding.

| Offset | Bytes | Value |
|---|---|---|
| 0 | 1 | Version = 1 |
| 1 | 1 | Operating mode, existing SatMode values |
| 2 | 4 | Snapshot HAL milliseconds |
| 6 | 4 | Mode generation |
| 10 | 3 | Wheel state, fault, flags |
| 13 | 2 | Signed commanded wheel duty, permille |
| 15 | 7 | Left panel state, fault, flags, signed target centidegrees, signed commanded centidegrees |
| 22 | 7 | Right panel, same layout |
| 29 | 5 | Power policy, fault, flags, active activity mask, revoked mask |
| 34 | 4 | Reserved supply-current estimate in mA, meaningful only with estimate-valid flag |
| 38 | 4 | Denied power-request count |

Wheel flags: bit 0 hardware ready, bit 1 waiting for power, bit 2 command expired, bit 3 power denied. Wheel flags bits 4–5 carry the Auto yaw state (0 inactive or unavailable, 1 inhibited, 2 acquiring, 3 aligned). Bit 6 indicates budget exhaustion, with bits 4-5 set to inhibited for older consoles. Panel flags: bit 0 hardware ready, bit 1 PWM active, bit 2 expired, bit 3 power denied. Power flags: bit 0 configured, bit 1 motion permission, bit 2 current estimate valid. All other unspecified flag bits are reserved. Activity masks use Wheel=bit 0, LeftServo=bit 1, RightServo=bit 2. State/fault/policy values follow the enums in the actuator/power headers. Snapshot values describe commands and assumed settling, not measured position, motion, current or successful arrival.

MsgType::CommandResult=0x05 carries exactly two bytes: command ID and result (0 Accepted, 1 Rejected). Results are emitted for the four new supervisor commands; they indicate processing outcome, not physical completion. `status` captures after the supervisor's current command batch and poll; multiple status requests in a batch coalesce into one snapshot. Other accepted commands in that batch can affect its contents.

The controller communication task remains the only UART writer. A static eight-entry reply FIFO is nonblocking; it drains at most four replies per communication iteration. Full reply queues and UART send failures increment txFailed, while commands already applied remain applied. The existing receive wait may add up to a nominal 200 ms before replies are serviced, plus scheduling and bounded transmit time; this is not a measured response deadline. On the ground station, status uses a latest-value mailbox and command results an eight-entry FIFO. Unsupported diagnostic versions/lengths and malformed results are ignored; result overflow is counted as dropped. Explicit status/results print even when periodic telemetry is silenced. The console labels values as commanded and prints current estimate unavailable under the default staggered policy.

### Verification

`tests/actuator_supervisor.cpp` drives the actual wheel/panel task code, controller, supervisor and power guard using simulated clocks/RTOS/drivers. It covers wheel stop, pending-panel cancellation, ramp cancellation with retained holding/settling, generation and timestamp barriers, emergency disable, same-tick repeated emergency/query behavior, recovery refusal and no replay, power-activity timeout/recovery, invalid power configuration and millisecond wrap. The harness checks behavior across task steps; it does not simulate real preemption.

`tests/controller_replies.cpp` covers the actual controller reply FIFO, serialization, bounded draining, overflow and UART failure accounting. `tests/ground_station_replies.cpp` covers frame encoding/parsing, signed little-endian values, full diagnostic round-trip, latest snapshot delivery, version/length rejection and result queues. The console tests cover the four command mappings, malformed arguments, accepted/rejected printing, fault/holding diagnostics, unknown enum display and explicit status while telemetry is silenced.

Software verification on 3 December 2026: Debug, Release and GroundStation builds passed; all fourteen host executables passed with `-Wall -Wextra -Werror`. Compiler stack-usage files report a 480-byte Debug controller entry frame plus nested calls, supporting the increased allocation but not proving runtime stack margin. `git diff --check` passed. No board was flashed and no hardware results are claimed. Run the complete native GCC suite using Python and an installed `g++`:

```powershell
python tests/run_host_tests.py
```

The runner accepts `--compiler <path>` when GCC is not on PATH. It builds host executables under `build/` and stops on compilation or test failure.

Bench verification remains required: use `status` before and after each individual actuator command, verify output signals and physical direction/travel with external instruments, verify `stop` retains panel pulses and drains settling slots, verify `estop` disables pulses and reports Safe/faults, then verify `recover` leaves outputs inactive until fresh activation/movement. Record measured calibration, stack margin, input/stop latency and demonstration evidence before updating the requirement matrix.


## 16. Automatic yaw acquisition

Automatic yaw implements acquisition (FR-06), bounded reacquisition (FR-08), sensor-input inhibition (FR-03) and on-request tracking status (FR-02). VT-06 and VT-07 remain Waiting for physical evidence. Section 17 describes FR-07.

- The controller task calls `AutoYawControl::step` every 20 ms in armed Auto. Light scans and, in an IMU-enabled build, gyro samples must postdate arming and be younger than 60 ms. Missing, invalid, future-dated or unusable inputs inhibit drive. A fused request is timestamped with the newer sample and expires when either sample goes stale or a phase deadline is reached. A stopped or invalidated request is discarded at the wheel permission boundary.
- A dominant side sensor selects a coarse turn. A dominant rear sensor selects a provisional right turn. When the front array dominates and has usable light, signed horizontal error selects the fine turn. The provisional alignment deadband is 50 permille to enter and 80 permille to leave. `Aligned` reports the LDR deadband, with the presentation's ±10° target requiring independent measurement.
- Observed motor breakaway is 675 permille (67.5%). Auto uses 850 permille coarse duty and 750 permille fine duty, with positive duty assumed to yaw the body right. Each attempt allows five drive windows with at least 200 ms between windows. The windows are 300 ms for light-only builds and a provisional 160 ms for IMU-enabled builds. The first nonzero PWM write starts the window and consumes a burst. The wheel task enforces the deadline independently of the supervisor. A 500 ms pre-drive wait can time out without consuming a burst. After budget exhaustion, leave and re-enter Auto or send `stop` followed by a fresh `mode 1`.
- In the front sector, the fused controller maps LDR error outside the deadband to a desired yaw rate of 8–30 deg/s in the direction of the light. Inside the deadband it targets 0 deg/s. It applies a bounded pulse in the direction of the difference between desired and measured yaw rate when that difference exceeds 4 deg/s. This allows counter-torque during approach and correction of reverse motion after alignment. It reports Aligned after 300 ms inside the optical deadband and at or below 4 deg/s, then permits panel tracking. Coarse acquisition still uses LDR direction. The magnetometer and DMP heading are unused by this controller.
- After 300 ms of continuous usable alignment, Auto qualifies for another attempt. Then 200 ms of continuous usable displacement beyond the yaw exit threshold, or with a dominant side or rear sensor, is required before drive can restart. An unusable or stale frame breaks the dwell. Brief alignment does not refill the burst budget. Both dwell times are provisional.
- `mode 1` arms Auto on entry. `stop` inhibits Auto until an explicit fresh `mode 1`. Mode changes and faults cancel requests. Existing wheel ramp, reversal and power limits still apply. The ground-station `status` prints inhibited, acquiring, aligned or budget exhausted in Auto using the existing status frame. Acquiring includes displacement confirmation and the interval between drive windows.

Build the fused firmware with `cmake --preset Debug -B build/DebugImu -DCUBESAT_MOTION_DRIVER_DIR=Middlewares/Third_Party/MotionDriver` and `cmake --build build/DebugImu`. The assumed mounting is sensor +Z for rightward body yaw. With the wheel disabled in Manual, rotate the body right by hand and confirm positive raw Z rate on USART2, then check that the stationary reading stays within the settle threshold. Verify Manual duty sign separately. Compare peak reverse excursion and settling time against the light-only build using the same lamp offsets in both directions. Wheel speed and physical suppression of kickback remain unmeasured.

Fusion software verification passed in Debug, IMU-enabled Debug, Release and GroundStation builds and all 17 host executables. The fused yaw tests cover counter-torque before alignment, correction during reverse motion, the settling dwell and cancellation on stale input. The supervisor test covers pre-arm gyro rejection and independent wheel expiry when the older sensor input goes stale.

Software verification: Debug, Release, GroundStation and IMU-enabled Debug builds passed. All 16 host executables passed, including pure yaw decisions and supervisor-to-wheel expiry, stop and rearm checks.

Bench verification for VT-06: first verify LDR direction and the wheel's body-yaw sign in Manual. Place a stationary lamp off-axis on either side, select Auto and use `status` to observe acquisition and alignment. Record external yaw angle, acquisition time and wheel-disable timing for a controlled stale-frame condition. Verify `stop`, rearming and exhausted-budget behavior. Use the recorded ±10° target for yaw acceptance and retain the existing VT-06 result until hardware evidence is available.


For VT-07, hold a stationary lamp until alignment qualifies, then move it beyond the yaw deadband. Observe reacquisition and resumed panel tilt without a new mode command. Also check a short disturbance, a persistent error that exhausts the budget, and displacement while a panel holds the settling slot. Confirm the wheel starts after slot release and the inter-activity gap, and measure its drive window from the first nonzero PWM.

Software verification for reacquisition: Debug, Release, GroundStation and IMU-enabled Debug builds passed. All 17 host executables passed, including renewed burst budget after alignment, dwell interruption, exhaustion latching and console display.

## 17. Automatic panel tilt

The supervisor issues panel targets in armed Auto once the front light estimate reports yaw alignment. The pure `AutoPanelControl` maps the vertical front-array error into elevation, adds per-panel mounting offsets and clamps the resulting angles to each channel's configured travel. The panel driver continues to handle PWM calibration and mirrored mounting. The startup mapping is provisional: 0 permille at level, +3 centidegrees per permille, elevation limited to plus or minus 15 degrees, a 2-degree retarget deadband and zero mounting offsets. Verify the sign and fit the mapping against known lamp elevations after manual servo bring-up.

Both panel requests use the original scan timestamp and a lifetime of at most 60 ms. Fresh scans renew pending targets through the existing per-panel submit path. The power guard staggers movement and preserves settling reservations. An invalid or stale estimate or loss of yaw alignment cancels pending targets at the next supervisor poll. Requests can also expire in the panel task without a new supervisor poll. Normal cancellation retains the most recent PWM; mode changes and `stop` cancel both channels immediately and `estop` disables PWM. After `stop`, a fresh `mode 1` and post-arm light frame are required.

For FR-07 / VT-06, after confirming safe manual travel, use a stationary lamp at known elevations and observe both target and commanded angles using `status` while independently measuring panel angles. Verify staggered starts, stale-input inhibition and cancellation during `stop` or a mode transition. The existing wire format reports commanded positions and task states. VT-06 remains Waiting for physical evidence.

Software verification: Debug, Release, GroundStation and IMU-enabled Debug builds passed. All 17 host executables passed, including the supervisor regression for post-arm frame gating, staggered tilt, expiry while waiting, stop/rearm and yaw gating.
