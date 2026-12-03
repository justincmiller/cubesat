#pragma once
#ifdef __cplusplus
extern "C" {
#endif
// Register-only kill for fatal, non-returning fault paths. No HAL/RTOS calls.
void Wheel_DisableOutputs(void);
#ifdef __cplusplus
}
#endif
