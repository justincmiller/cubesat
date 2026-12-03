#pragma once

#include <array>
#include <cstdint>

namespace imu {

struct EulerAnglesCdeg {
    std::int16_t pitchCdeg{};
    std::int16_t rollCdeg{};
    std::int16_t yawCdeg{};
};

/// Converts a WXYZ signed-Q30 quaternion into aerospace ZYX Euler angles in centidegrees.
/// Returns false and clears `out` if the quaternion has near-zero norm or non-finite values.
[[nodiscard]] bool quaternionQ30ToEulerCdeg(const std::array<std::int32_t, 4>& q30,
                                            EulerAnglesCdeg& out);

} // namespace imu
