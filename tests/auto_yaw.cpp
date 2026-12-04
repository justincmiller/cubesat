#include "AutoYawControl.hpp"
#include <cassert>

int main() {
    AutoYawControl control;
    light::Sample sample{};
    std::optional<std::uint32_t> driveStarted;
    const auto step = [&](std::uint32_t now, std::uint32_t captured) {
        sample.capturedAtMs = captured;
        const auto decision = control.step(&sample, now, driveStarted);
        if (!decision.request) driveStarted.reset();
        else if (!driveStarted) driveStarted = now;
        return decision;
    };
    const auto reset = [&] { control.reset(); driveStarted.reset(); };
    assert(!control.step(nullptr, 0, {}).request);
    assert(step(0, 0).state == AutoYawState::Inhibited);
    sample.estimate.valid = true;
    assert(step(0, 0).state == AutoYawState::Inhibited);
    sample.estimate.coarseDirection = light::Direction::Left;
    const auto left = step(4, UINT32_MAX - 2);
    assert(left.request && left.request->dutyPermille == -150);
    assert(left.request->issuedAtMs == UINT32_MAX - 2 && left.request->validForMs == 60);
    assert(step(5, 6).state == AutoYawState::Inhibited);
    assert(!step(204, 204).request);
    assert(step(205, 205).request);

    reset();
    sample.estimate.coarseDirection = light::Direction::Front;
    assert(step(0, 0).state == AutoYawState::Inhibited);
    sample.estimate.frontUsable = true;
    sample.estimate.horizontalPermille = 50;
    assert(step(1, 1).state == AutoYawState::Aligned);
    sample.estimate.horizontalPermille = 80;
    assert(step(2, 2).state == AutoYawState::Aligned);
    sample.estimate.horizontalPermille = 81;
    assert(step(3, 3).request->dutyPermille == 100);
    assert(step(193, 193).request->validForMs == 10);
    assert(!step(203, 203).request);

    reset();
    sample.estimate.coarseDirection = light::Direction::Rear;
    for (std::uint32_t now = 0; now < 2000; now += 400) {
        assert(step(now, now).request->dutyPermille == 150);
        assert(!step(now + 200, now + 200).request);
    }
    assert(step(2000, 2000).state == AutoYawState::BudgetExhausted);
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.estimate.horizontalPermille = 0;
    assert(step(2400, 2400).state == AutoYawState::BudgetExhausted);
    reset();
    sample.estimate.coarseDirection = light::Direction::Rear;
    assert(step(2401, 2401).request);

    // Use four bursts, then align long enough to qualify for a new attempt.
    reset();
    for (std::uint32_t now = 0; now < 1600; now += 400) {
        assert(step(now, now).request);
        assert(!step(now + 200, now + 200).request);
    }
    sample.estimate.coarseDirection = light::Direction::Front;
    for (std::uint32_t now = 1600; now <= 1900; now += 20)
        assert(step(now, now).state == AutoYawState::Aligned);

    // Brief displacement and a missing frame cannot qualify reacquisition.
    sample.estimate.horizontalPermille = 120;
    for (std::uint32_t now = 1920; now <= 2080; now += 20)
        assert(!step(now, now).request);
    assert(control.step(nullptr, 2100, driveStarted).state == AutoYawState::Inhibited);
    driveStarted.reset();
    for (std::uint32_t now = 2120; now < 2320; now += 20)
        assert(!step(now, now).request);
    assert(step(2320, 2320).request->dutyPermille == 100);
    assert(!step(2520, 2520).request);
    assert(step(2720, 2720).request); // A second burst proves the budget was renewed.
    sample.estimate.horizontalPermille = 0;
    const auto realigned = step(2740, 2740);
    assert(realigned.state == AutoYawState::Aligned && !realigned.request);

    // A momentary alignment at the end of the fifth burst cannot refill it.
    reset();
    sample.estimate.coarseDirection = light::Direction::Left;
    for (std::uint32_t now = 0; now < 1600; now += 400) {
        assert(step(now, now).request);
        assert(!step(now + 200, now + 200).request);
    }
    assert(step(1600, 1600).request);
    sample.estimate.coarseDirection = light::Direction::Front;
    assert(step(1620, 1620).state == AutoYawState::Aligned);
    sample.estimate.horizontalPermille = 120;
    assert(step(1640, 1640).state == AutoYawState::BudgetExhausted);

    // No PWM acknowledgement means the wait can expire without spending a burst.
    reset();
    for (std::uint32_t attempt = 0; attempt < 6; ++attempt) {
        const auto start = attempt * 700;
        sample.capturedAtMs = start;
        assert(control.step(&sample, start, {}).request);
        sample.capturedAtMs = start + 480;
        assert(control.step(&sample, start + 480, {}).request->validForMs == 20);
        sample.capturedAtMs = start + 500;
        assert(!control.step(&sample, start + 500, {}).request);
        sample.capturedAtMs = start + 699;
        assert(!control.step(&sample, start + 699, {}).request);
    }
    assert(step(4200, 4200).request);
}
