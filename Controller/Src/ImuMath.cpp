#include "ImuMath.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {

constexpr float q30Scale = static_cast<float>(1ULL << 30U);
constexpr float minNormSq = 1e-6f;
constexpr float radToCdeg = 18000.0f / std::numbers::pi_v<float>;

std::int16_t clampToCdeg(float radians, long minCdeg, long maxCdeg) {
    const long rounded = std::lround(radians * radToCdeg);
    return static_cast<std::int16_t>(std::clamp(rounded, minCdeg, maxCdeg));
}

} // namespace

namespace imu {

bool quaternionQ30ToEulerCdeg(const std::array<std::int32_t, 4>& q30, EulerAnglesCdeg& out) {
    float w = static_cast<float>(q30[0]) / q30Scale;
    float x = static_cast<float>(q30[1]) / q30Scale;
    float y = static_cast<float>(q30[2]) / q30Scale;
    float z = static_cast<float>(q30[3]) / q30Scale;

    const float normSq = w * w + x * x + y * y + z * z;
    if (!std::isfinite(normSq) || normSq < minNormSq) {
        out = {};
        return false;
    }

    const float invNorm = 1.0f / std::sqrt(normSq);
    w *= invNorm;
    x *= invNorm;
    y *= invNorm;
    z *= invNorm;

    const float sinrCosp = 2.0f * (w * x + y * z);
    const float cosrCosp = 1.0f - 2.0f * (x * x + y * y);
    const float rollRad = std::atan2(sinrCosp, cosrCosp);

    const float sinp = std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
    const float pitchRad = std::asin(sinp);

    const float sinyCosp = 2.0f * (w * z + x * y);
    const float cosyCosp = 1.0f - 2.0f * (y * y + z * z);
    const float yawRad = std::atan2(sinyCosp, cosyCosp);

    out.rollCdeg = clampToCdeg(rollRad, -18000L, 18000L);
    out.pitchCdeg = clampToCdeg(pitchRad, -9000L, 9000L);
    out.yawCdeg = clampToCdeg(yawRad, -18000L, 18000L);
    return true;
}

} // namespace imu
