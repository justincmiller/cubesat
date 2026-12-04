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
    assert(left.request && left.request->dutyPermille == -850);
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
    assert(step(3, 3).request->dutyPermille == 750);
    assert(step(293, 293).request->validForMs == 10);
    assert(!step(303, 303).request);

    reset();
    sample.estimate.coarseDirection = light::Direction::Rear;
    for (std::uint32_t now = 0; now < 2500; now += 500) {
        assert(step(now, now).request->dutyPermille == 850);
        assert(!step(now + 300, now + 300).request);
    }
    assert(step(2500, 2500).state == AutoYawState::BudgetExhausted);
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.estimate.horizontalPermille = 0;
    assert(step(2900, 2900).state == AutoYawState::BudgetExhausted);
    reset();
    sample.estimate.coarseDirection = light::Direction::Rear;
    assert(step(2901, 2901).request);

    // Use four bursts, then align long enough to qualify for a new attempt.
    reset();
    for (std::uint32_t now = 0; now < 2000; now += 500) {
        assert(step(now, now).request);
        assert(!step(now + 300, now + 300).request);
    }
    sample.estimate.coarseDirection = light::Direction::Front;
    for (std::uint32_t now = 2000; now <= 2300; now += 20)
        assert(step(now, now).state == AutoYawState::Aligned);

    // Brief displacement and a missing frame cannot qualify reacquisition.
    sample.estimate.horizontalPermille = 120;
    for (std::uint32_t now = 2320; now <= 2480; now += 20)
        assert(!step(now, now).request);
    assert(control.step(nullptr, 2500, driveStarted).state == AutoYawState::Inhibited);
    driveStarted.reset();
    for (std::uint32_t now = 2520; now < 2720; now += 20)
        assert(!step(now, now).request);
    assert(step(2720, 2720).request->dutyPermille == 750);
    assert(!step(3020, 3020).request);
    assert(step(3220, 3220).request); // A second burst proves the budget was renewed.
    sample.estimate.horizontalPermille = 0;
    const auto realigned = step(3240, 3240);
    assert(realigned.state == AutoYawState::Aligned && !realigned.request);

    // A momentary alignment at the end of the fifth burst cannot refill it.
    reset();
    sample.estimate.coarseDirection = light::Direction::Left;
    for (std::uint32_t now = 0; now < 2000; now += 500) {
        assert(step(now, now).request);
        assert(!step(now + 300, now + 300).request);
    }
    assert(step(2000, 2000).request);
    sample.estimate.coarseDirection = light::Direction::Front;
    assert(step(2020, 2020).state == AutoYawState::Aligned);
    sample.estimate.horizontalPermille = 120;
    assert(step(2040, 2040).state == AutoYawState::BudgetExhausted);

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

    // The optical error points right, but excessive rightward rate needs left torque.
    AutoYawControl fused(true);
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.estimate.horizontalPermille = 100;
    sample.capturedAtMs = 100;
    YawRateSample rate{120, 2500};
    auto fusedDecision = fused.step(&sample, 120, {}, &rate);
    assert(fusedDecision.request && fusedDecision.request->dutyPermille == -750);
    assert(fusedDecision.request->issuedAtMs == 120 && fusedDecision.request->validForMs == 40);
    assert(fusedDecision.request->maximumDriveMs == 160);
    sample.capturedAtMs = 180;
    assert(fused.step(&sample, 180, 130, &rate).state == AutoYawState::Inhibited);
    assert(fused.step(&sample, 180, {}, nullptr).state == AutoYawState::Inhibited);

    fused.reset();
    sample.estimate.horizontalPermille = 0;
    for (std::uint32_t now = 200; now <= 500; now += 20) {
        sample.capturedAtMs = now;
        rate = {now, 0};
        fusedDecision = fused.step(&sample, now, {}, &rate);
        assert(!fusedDecision.request);
        assert(fusedDecision.state == (now == 500 ? AutoYawState::Aligned : AutoYawState::Acquiring));
    }
    // Spin-down moves the body left even while the lamp is centered.
    sample.capturedAtMs = 520;
    rate = {520, -2000};
    fusedDecision = fused.step(&sample, 520, {}, &rate);
    assert(fusedDecision.state == AutoYawState::Acquiring);
    assert(fusedDecision.request && fusedDecision.request->dutyPermille == 750);
    sample.capturedAtMs = 540;
    rate = {540, 0};
    fusedDecision = fused.step(&sample, 540, 520, &rate);
    assert(fusedDecision.state == AutoYawState::Acquiring && !fusedDecision.request);
}
