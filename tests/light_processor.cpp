#include "LightProcessor.hpp"
#include <cassert>
#include <limits>

using namespace light;
int main() {
    LightProcessor processor;
    RawLightFrame frame{};
    auto result = processor.process(frame);
    assert(result.valid && !result.frontUsable && result.coarseDirection == Direction::Unknown);
    frame.counts.fill(1000);
    processor.reset();
    result = processor.process(frame);
    assert(result.frontUsable && result.horizontalPermille == 0 && result.verticalPermille == 0);
    assert(result.coarseDirection == Direction::Front);
    assert(result.calibrated[Top] == 0); // absent optional input is ignored

    frame.counts = {100, 900, 100, 900, 0, 0, 0, 0};
    processor.reset(); result = processor.process(frame);
    assert(result.horizontalPermille == 800 && result.verticalPermille == 0);
    frame.counts = {900, 900, 100, 100, 0, 0, 3000, 0};
    processor.reset(); result = processor.process(frame);
    assert(result.verticalPermille == 800 && result.coarseDirection == Direction::Rear);
    frame.counts[Left] = 4000;
    processor.reset(); assert(processor.process(frame).coarseDirection == Direction::Left);
    frame.counts[Right] = 4095;
    processor.reset(); assert(processor.process(frame).coarseDirection == Direction::Right);

    frame.counts.fill(0); processor.reset(); (void)processor.process(frame);
    frame.counts.fill(1000); result = processor.process(frame);
    assert(result.calibrated[UL] == 250); // filter step
    frame.presentMask = 0x7e;
    assert(!processor.process(frame).valid);
    frame.presentMask = requiredChannels;
    assert(processor.process(frame).calibrated[UL] == 1000); // reseed after invalidity
    frame.counts[UL] = 4096;
    assert(!processor.process(frame).valid);

    LightCalibration calibration;
    calibration.offsetCounts[UL] = 200;
    calibration.gainQ12[UR] = 8192;
    LightProcessor calibrated(calibration);
    frame.counts.fill(3000); frame.counts[UL] = 100;
    result = calibrated.process(frame);
    assert(result.calibrated[UL] == 0 && result.calibrated[UR] == 4095);
    frame.presentMask = 0xff;
    assert(calibrated.process(frame).calibrated[Top] == 3000);

    assert(isFresh(59, 0)); assert(!isFresh(60, 0));
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(isFresh(10, max - 20)); assert(!isFresh(50, max - 20));
}
