#pragma once

#include "imu.h"

namespace imu::motionDriver {

// Only the sensor task calls the driver and owns I2C1 during bring-up.
enum class ReadResult { empty, ready, fault };

[[nodiscard]] bool start(Diagnostic& diag);
[[nodiscard]] ReadResult readNewest(Sample& sample, Diagnostic& diag);

} // namespace imu::motionDriver
