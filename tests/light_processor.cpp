#include "LightProcessor.hpp"
#include <cassert>
#include <limits>

using namespace light;
int main() {
    LightProcessor processor;
    RawLightFrame frame{};
    auto result = processor.Process(frame);
    assert(result.valid && !result.front_usable && result.coarse_direction == Direction::Unknown);
    frame.counts.fill(1000);
    processor.Reset();
    result = processor.Process(frame);
    assert(result.front_usable && result.horizontal_permille == 0 && result.vertical_permille == 0);
    assert(result.coarse_direction == Direction::Front);
    assert(result.calibrated[Top] == 0); // absent optional input is ignored

    frame.counts = {100, 900, 100, 900, 0, 0, 0, 0};
    processor.Reset(); result = processor.Process(frame);
    assert(result.horizontal_permille == 800 && result.vertical_permille == 0);
    frame.counts = {900, 900, 100, 100, 0, 0, 3000, 0};
    processor.Reset(); result = processor.Process(frame);
    assert(result.vertical_permille == 800 && result.coarse_direction == Direction::Rear);
    frame.counts[Left] = 4000;
    processor.Reset(); assert(processor.Process(frame).coarse_direction == Direction::Left);
    frame.counts[Right] = 4095;
    processor.Reset(); assert(processor.Process(frame).coarse_direction == Direction::Right);

    frame.counts.fill(0); processor.Reset(); (void)processor.Process(frame);
    frame.counts.fill(1000); result = processor.Process(frame);
    assert(result.calibrated[UL] == 250); // filter step
    frame.present_mask = 0x7e;
    assert(!processor.Process(frame).valid);
    frame.present_mask = kRequiredChannels;
    assert(processor.Process(frame).calibrated[UL] == 1000); // reseed after invalidity
    frame.counts[UL] = 4096;
    assert(!processor.Process(frame).valid);

    LightCalibration calibration;
    calibration.offset_counts[UL] = 200;
    calibration.gain_q12[UR] = 8192;
    LightProcessor calibrated(calibration);
    frame.counts.fill(3000); frame.counts[UL] = 100;
    result = calibrated.Process(frame);
    assert(result.calibrated[UL] == 0 && result.calibrated[UR] == 4095);
    frame.present_mask = 0xff;
    assert(calibrated.Process(frame).calibrated[Top] == 3000);

    assert(IsFresh(59, 0)); assert(!IsFresh(60, 0));
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(IsFresh(10, max - 20)); assert(!IsFresh(50, max - 20));
}
