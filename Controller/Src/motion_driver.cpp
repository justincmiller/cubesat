#include "motion_driver.h"

#include "FreeRTOS.h"
#include "i2c.h"
#include "motion_driver_port/board-st_discovery.h"
#include "task.h"

extern "C" {
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
}

namespace {
constexpr unsigned char legacy_address = 0x68;
constexpr std::array<unsigned char, 2> imu_addresses{legacy_address, 0x69};
constexpr unsigned char who_am_i_reg = 0x75;
constexpr unsigned char mpu9250_id = 0x71;
constexpr unsigned char int_pin_cfg_reg = 0x37;
constexpr unsigned char int_push_pull_active_high_pulse = 0;
constexpr unsigned char fifo_count_reg = 0x72;
constexpr unsigned short fifo_rate_hz = 50;
constexpr std::uint32_t i2c_timeout_ms = 10;
constexpr auto max_packets = 4U;
constexpr unsigned char motion_sensors = INV_XYZ_ACCEL | INV_XYZ_GYRO;

constexpr bool use_dmp = CUBESAT_IMU_DMP;
constexpr unsigned short dmp_features = DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_TAP |
                                        DMP_FEATURE_SEND_RAW_ACCEL | DMP_FEATURE_SEND_RAW_GYRO |
                                        DMP_FEATURE_GYRO_CAL;
constexpr unsigned short sensor_axis_orientation = 0 | (1 << 3) | (2 << 6);
// Six signed 16-bit motion values, plus four Q30 components and gesture bytes in DMP mode.
constexpr auto packet_bytes = use_dmp ? 32U : 12U;

unsigned char imu_address = legacy_address;
bool bus_failed;

std::uint16_t HalAddress(unsigned char address) {
    const auto address_7bit = address == legacy_address ? imu_address : address;
    return static_cast<std::uint16_t>(address_7bit << 1);
}

int CheckTransfer(HAL_StatusTypeDef status) {
    if (status != HAL_OK) {
        bus_failed = true;
        return -1;
    }
    return 0;
}

bool FindSensor() {
    for (const auto address : imu_addresses) {
        unsigned char id{};
        if (HAL_I2C_Mem_Read(&hi2c1, static_cast<std::uint16_t>(address << 1), who_am_i_reg,
                             I2C_MEMADD_SIZE_8BIT, &id, 1, i2c_timeout_ms) == HAL_OK &&
            id == mpu9250_id) {
            imu_address = address;
            return true;
        }
    }
    return false;
}
} // namespace

extern "C" int Sensors_I2C_WriteRegister(unsigned char address, unsigned char reg,
                                         unsigned short length, const unsigned char *data) {
    // The HAL's blocking write API accepts a mutable pointer and only reads the buffer.
    return CheckTransfer(HAL_I2C_Mem_Write(&hi2c1, HalAddress(address), reg, I2C_MEMADD_SIZE_8BIT,
                                          const_cast<unsigned char *>(data), length, i2c_timeout_ms));
}

extern "C" int Sensors_I2C_ReadRegister(unsigned char address, unsigned char reg,
                                        unsigned short length, unsigned char *data) {
    return CheckTransfer(HAL_I2C_Mem_Read(&hi2c1, HalAddress(address), reg, I2C_MEMADD_SIZE_8BIT,
                                         data, length, i2c_timeout_ms));
}

extern "C" void mdelay(unsigned long milliseconds) {
    if (milliseconds != 0) {
        // Allow for quantization and a call just before a tick edge.
        vTaskDelay(pdMS_TO_TICKS(milliseconds) + 1);
    }
}

extern "C" void get_tick_count(unsigned long *milliseconds) {
    *milliseconds = HAL_GetTick();
}

namespace imu::motion_driver {

bool Start() {
    bus_failed = false;
    if (HAL_I2C_DeInit(&hi2c1) != HAL_OK || HAL_I2C_Init(&hi2c1) != HAL_OK ||
        !FindSensor() || mpu_init(nullptr) != 0 || mpu_set_sensors(motion_sensors) != 0 ||
        mpu_set_int_level(0) != 0 ||
        // The legacy polarity setter changes its cache only. Apply it to the pin.
        Sensors_I2C_WriteRegister(legacy_address, int_pin_cfg_reg, 1,
                                  &int_push_pull_active_high_pulse) != 0 || bus_failed) {
        return false;
    }

    if constexpr (use_dmp) {
        // The 6.12 reference enables tap to keep the IRQ at the selected FIFO rate.
        // Gesture callbacks are unused. Fusion uses the full scales from mpu_init().
        return dmp_load_motion_driver_firmware() == 0 &&
               dmp_set_orientation(sensor_axis_orientation) == 0 &&
               dmp_enable_feature(dmp_features) == 0 && dmp_set_fifo_rate(fifo_rate_hz) == 0 &&
               mpu_set_dmp_state(1) == 0 && !bus_failed;
    }
    return mpu_set_sample_rate(fifo_rate_hz) == 0 && mpu_configure_fifo(motion_sensors) == 0 &&
           !bus_failed;
}

ReadResult ReadNewest(Sample &sample) {
    // An IRQ can arrive with no complete packet, and DMP 6.12 also reports empty as an error.
    unsigned char count[2]{};
    if (Sensors_I2C_ReadRegister(legacy_address, fifo_count_reg, sizeof(count), count) != 0) {
        return ReadResult::fault;
    }
    const auto packet_count = ((static_cast<unsigned>(count[0]) << 8) | count[1]) / packet_bytes;
    if (packet_count == 0) {
        return ReadResult::empty;
    }
    if (packet_count > max_packets) {
        return ReadResult::fault;
    }

    unsigned char more{};
    for (unsigned packet = 0; packet < max_packets; ++packet) {
        unsigned long driver_read_ms{};
        if constexpr (use_dmp) {
            long quat[4]{};
            short sensors{};
            constexpr auto expected = motion_sensors | INV_WXYZ_QUAT;
            if (dmp_read_fifo(sample.gyro_counts.data(), sample.accel_counts.data(), quat,
                              &driver_read_ms, &sensors, &more) != 0 || (sensors & expected) != expected) {
                return ReadResult::fault;
            }
            for (unsigned i = 0; i < sample.quaternion_q30.size(); ++i) {
                sample.quaternion_q30[i] = static_cast<std::int32_t>(quat[i]);
            }
        } else {
            unsigned char sensors{};
            if (mpu_read_fifo(sample.gyro_counts.data(), sample.accel_counts.data(), &driver_read_ms,
                              &sensors, &more) != 0 || (sensors & motion_sensors) != motion_sensors) {
                return ReadResult::fault;
            }
        }
        if (bus_failed) {
            return ReadResult::fault;
        }
        if (more == 0) {
            sample.has_quaternion = use_dmp;
            return ReadResult::ready;
        }
    }
    return ReadResult::fault;
}

} // namespace imu::motion_driver
