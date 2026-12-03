# AGENTS.md

## Project
ECED 4402 ground-based CubeSat prototype for solar tracking. Target STM32F411RE Nucleo, STM32 HAL and FreeRTOS. Prioritize a reliable, demonstrable implementation over flight-grade features or premature optimization.

Read [docs/project.md](docs/project.md) before changing system behaviour, hardware interfaces, RTOS architecture or requirements. It defines the three operating modes, hardware mapping and demonstration verification matrix.

## Repository and build
- Application: `Controller/Src/` and `Controller/Inc/`; keep generated `Core/` code in C11 and application code in ISO C++23.
- Preserve `Controller_Init()` and its C linkage. Initialize RTOS objects before the existing scheduler starts; never start a second scheduler.
- Preserve CubeMX `USER CODE` regions, configure peripherals through the `.ioc` where practical, and keep generated files consistent. Do not modify vendor HAL/FreeRTOS sources unless explicitly justified.
- Register new application sources/includes in the root `CMakeLists.txt`, not the regenerated CMake file. Retain disabled exceptions and RTTI; do not rely on thread-safe local static initialization.
- Use the existing ARM GNU toolchain, CMake and Ninja. From the repository root:
  ```sh
  cmake --preset Debug
  cmake --build --preset Debug
  ```
  Use the `Release` preset for optimized builds. Report build failures or unavailable tooling; do not claim hardware tests were run unless they were.

## Implementation rules
- Use native FreeRTOS APIs in application tasks; retain the existing CMSIS-RTOS2 startup integration. Use bounded periodic loops (`vTaskDelayUntil`) and event-driven blocking rather than polling or busy-waiting.
- Define task ownership, priorities, periods, stack sizes, message lifetimes and timeouts explicitly. Use queues/notifications for communication; protect shared resources. Never use `volatile` as task synchronization. Use ISR-safe APIs and valid NVIC priorities.
- Use lower camelCase for project-owned C++ functions, variables, fields, constants and namespaces; use UpperCamelCase for types and enum labels. Private members may use an `m` prefix. Preserve required C ABI, HAL/FreeRTOS, standard-library and vendor spellings and existing file names.
- Keep control algorithms separate from HAL access and scheduling. Prefer fixed-size, trivially copyable queue messages, named constants, explicit units, and existing naming/style conventions. Avoid runtime allocation and unbounded blocking in control paths.
- Maintain a single authoritative mode state and one normal writer per actuator. Enforce safe startup, bounded outputs, stale-data/command handling and safe mode transitions. Use command-driven actuator operation with staggered high-current activities by default, as requested by the user. Keep startup outputs inactive and document provisional hardware parameters.
- Preserve the established pin map, timer/timebase assignments and protocol compatibility. Flag hardware or configuration conflicts before making changes.

## Verification
- Make small, reviewable changes; build after each logical change. Prefer tests for pure control logic and independent peripheral bring-up before integration.
- Trace behaviour changes to requirement IDs in `docs/project.md`. Maintain the requirement matrix; do not mark a requirement passed without recorded evidence.
- The recorded demonstration must be at most 20 minutes and cover at least six functional requirements. Keep core mode transitions, manual motion, automatic tracking and sleep/wake testable without reflashing.
- Clearly distinguish implemented behaviour, assumptions, proposed parameters and measured results. Do not fabricate results or silently change acceptance criteria.
