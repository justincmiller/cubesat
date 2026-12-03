#pragma once

#include <array>
#include <cstdint>

namespace imu {

struct Sample {
    // Data-ready interrupt time in milliseconds on the HAL clock.
    std::uint32_t data_ready_ms;
    std::uint32_t sequence;
    // Sensor axes, pending mounting calibration. Full scale is +/-2000 deg/s and +/-2 g.
    std::array<std::int16_t, 3> gyro_counts;
    std::array<std::int16_t, 3> accel_counts;
    // Six-axis relative orientation in signed Q30, WXYZ order.
    std::array<std::int32_t, 4> quaternion_q30;
    bool has_quaternion;
};

// Called once by Controller_Init before the scheduler starts.
void Init();

// Called by tasks. Copies a fresh sample on success and clears the output otherwise.
[[nodiscard]] bool ReadLatest(Sample &sample);

} // namespace imu
