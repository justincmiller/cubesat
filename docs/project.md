# CubeSat project context

**ECED 4402 — Real-Time Systems | 2 December 2026**

This is a ground-based classroom prototype, not an operational spacecraft. The body rotates in yaw on a passive bearing-supported vertical shaft using an internal reaction wheel; two solar panels tilt on horizontal axes using positional servos. The objective is to acquire the dominant light source and orient the body and panels towards it. Indoor testing uses a lamp; LDR balance is a pointing proxy, not a direct measurement of generated solar power.

## 1. Current firmware baseline

Reference: `justincmiller/cubesat`, `main`, inspected 2 December 2026. The following describes committed source, not verified on-target operation.

- `Controller/Src/controller.cpp`: a native FreeRTOS LED-toggle task, priority 24, stack depth 256 words, approximately 500 ms delay. Replace or repurpose this bring-up task as appropriate.
- `Controller/Inc/controller.h`: C-compatible `Controller_Init()` declaration. `Core/Src/freertos.c` calls it inside `MX_FREERTOS_Init()`; `main.c` calls `osKernelInitialize()`, `MX_FREERTOS_Init()`, then `osKernelStart()`.
- CMake target `cubesat-rtos`; C11 generated code and C++23 application code; Debug/Release Ninja presets, ARM GNU hard-float Cortex-M4 toolchain, no C++ exceptions or RTTI. Output normally `build/Debug/cubesat-rtos.elf`.
- Generated peripheral initialization currently includes GPIO and USART2 only. ADC, I2C1, USART1 and actuator PWM still require configuration and bring-up. TIM11 is the HAL timebase; preserve it. USART2 is available for the existing debug interface; do not confuse it with the planned ESP32 USART1 link.
- `Core/Inc/FreeRTOSConfig.h`: FreeRTOS 10.3.1 configuration, 1 kHz tick, preemption enabled, 56 priorities, heap_4 with 32 KiB heap, static and dynamic allocation supported, timers enabled (priority 2), stack-overflow checking level 2, malloc-failure hook and stack high-water API enabled. NVIC library syscall threshold is 5 (numerically lower IRQ priorities must not call RTOS APIs). Existing fault hooks are empty; `Error_Handler()` disables interrupts and loops, but does not explicitly make actuator outputs safe. Correct before powered actuator tests. Verify floating-point context handling against the bundled ARM_CM4F port before relying on floating-point control across tasks.

Source links: [CMakeLists.txt](https://github.com/justincmiller/cubesat/blob/main/CMakeLists.txt), [CMakePresets.json](https://github.com/justincmiller/cubesat/blob/main/CMakePresets.json), [controller.cpp](https://github.com/justincmiller/cubesat/blob/main/Controller/Src/controller.cpp), [freertos.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/freertos.c), [main.c](https://github.com/justincmiller/cubesat/blob/main/Core/Src/main.c), [FreeRTOSConfig.h](https://github.com/justincmiller/cubesat/blob/main/Core/Inc/FreeRTOSConfig.h).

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
