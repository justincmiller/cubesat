#pragma once
#ifdef __cplusplus
extern "C" {
#endif
// Fatal paths only: disables PWM; does not guarantee mechanical holding.
void Panel_DisableOutputs(void);
#ifdef __cplusplus
}
#endif
