#pragma once

#include <array>
#include <cstdint>

namespace imu {

struct Sample {
    // Data-ready interrupt time in milliseconds on the HAL clock.
    std::uint32_t dataReadyMs;
    std::uint32_t sequence;
    // Sensor axes, pending mounting calibration. Full scale is +/-2000 deg/s and +/-2 g.
    std::array<std::int16_t, 3> gyroCounts;
    std::array<std::int16_t, 3> accelCounts;
    // Six-axis relative orientation in signed Q30, WXYZ order.
    std::array<std::int32_t, 4> quaternionQ30;
    bool hasQuaternion;
};

struct Diagnostic {
    const char *stage;
    std::uint8_t whoAmI68;
    std::uint8_t whoAmI69;
    std::uint32_t i2cError;
    int driverCode;
    std::uint32_t irqCount;
};

struct EulerAnglesCdeg {
    std::int16_t pitchCdeg{};
    std::int16_t rollCdeg{};
    std::int16_t yawCdeg{};
};

/// Converts a WXYZ signed-Q30 quaternion into aerospace ZYX Euler angles in centidegrees.
/// Returns false and clears `out` if the quaternion has near-zero norm or non-finite values.
[[nodiscard]] bool quaternionQ30ToEulerCdeg(const std::array<std::int32_t, 4>& q30,
                                            EulerAnglesCdeg& out);

// Called once by Controller_Init before the scheduler starts.
void init();

// Called by tasks. Copies a fresh sample on success and clears the output otherwise.
[[nodiscard]] bool readLatest(Sample &sample);

// Copies the latest bring-up / runtime diagnostic state.
void getDiagnostic(Diagnostic &diag);

} // namespace imu
