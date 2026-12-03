#pragma once
#include "LightProcessor.hpp"
namespace light::adc {
void init();
[[nodiscard]] bool startFrame();
// Blocks for at most 5 ms. Stops DMA before returning, including on failure.
[[nodiscard]] bool finishFrame(RawLightFrame& frame);
void stop();
}
