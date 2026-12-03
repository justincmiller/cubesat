#pragma once
#include "LightProcessor.hpp"
namespace light::adc {
void Init();
[[nodiscard]] bool StartFrame();
// Blocks for at most 5 ms. Stops DMA before returning, including on failure.
[[nodiscard]] bool FinishFrame(RawLightFrame& frame);
void Stop();
}
