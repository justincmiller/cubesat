#include "ImuMath.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace {

constexpr double q30Scale = static_cast<double>(1ULL << 30U);

std::int32_t toQ30(double v) {
    return static_cast<std::int32_t>(std::llround(v * q30Scale));
}

bool nearCdeg(std::int16_t actual, std::int16_t expected, int tolerance = 2) {
    return std::abs(static_cast<int>(actual) - static_cast<int>(expected)) <= tolerance;
}

} // namespace

int main() {
    imu::EulerAnglesCdeg angles{123, 456, 789};

    // Zero quaternion must fail and clear output.
    assert(!imu::quaternionQ30ToEulerCdeg({0, 0, 0, 0}, angles));
    assert(angles.pitchCdeg == 0 && angles.rollCdeg == 0 && angles.yawCdeg == 0);

    // Identity quaternion -> (0, 0, 0).
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(1.0), 0, 0, 0}, angles));
    assert(angles.pitchCdeg == 0 && angles.rollCdeg == 0 && angles.yawCdeg == 0);

    // Pure +90 deg yaw (rotation about Z).
    const double s45 = std::sin(std::numbers::pi / 4.0);
    const double c45 = std::cos(std::numbers::pi / 4.0);
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(c45), 0, 0, toQ30(s45)}, angles));
    assert(nearCdeg(angles.pitchCdeg, 0));
    assert(nearCdeg(angles.rollCdeg, 0));
    assert(nearCdeg(angles.yawCdeg, 9000));

    // Pure -90 deg yaw.
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(c45), 0, 0, toQ30(-s45)}, angles));
    assert(nearCdeg(angles.pitchCdeg, 0));
    assert(nearCdeg(angles.rollCdeg, 0));
    assert(nearCdeg(angles.yawCdeg, -9000));

    // Pure +45 deg roll (rotation about X).
    const double s22_5 = std::sin(std::numbers::pi / 8.0);
    const double c22_5 = std::cos(std::numbers::pi / 8.0);
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(c22_5), toQ30(s22_5), 0, 0}, angles));
    assert(nearCdeg(angles.pitchCdeg, 0));
    assert(nearCdeg(angles.rollCdeg, 4500));
    assert(nearCdeg(angles.yawCdeg, 0));

    // Pure -30 deg pitch (rotation about Y).
    const double s15 = std::sin(-std::numbers::pi / 12.0);
    const double c15 = std::cos(-std::numbers::pi / 12.0);
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(c15), 0, toQ30(s15), 0}, angles));
    assert(nearCdeg(angles.pitchCdeg, -3000));
    assert(nearCdeg(angles.rollCdeg, 0));
    assert(nearCdeg(angles.yawCdeg, 0));

    // +90 deg pitch (gimbal lock boundary; asin argument clamped safely).
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(c45), 0, toQ30(s45), 0}, angles));
    assert(nearCdeg(angles.pitchCdeg, 9000));

    // Unnormalized quaternion (0.5x scale) still normalizes cleanly.
    assert(imu::quaternionQ30ToEulerCdeg({toQ30(0.5 * c45), 0, 0, toQ30(0.5 * s45)}, angles));
    assert(nearCdeg(angles.yawCdeg, 9000));

    return 0;
}
