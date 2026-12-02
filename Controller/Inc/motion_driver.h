#pragma once

#include "imu.h"

namespace imu::motion_driver {

// Only the sensor task calls the driver and owns I2C1 during bring-up.
enum class ReadResult { empty, ready, fault };

[[nodiscard]] bool Start();
[[nodiscard]] ReadResult ReadNewest(Sample &sample);

} // namespace imu::motion_driver
