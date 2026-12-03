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
constexpr unsigned char legacyAddress = 0x68;
constexpr std::array<unsigned char, 2> imuAddresses{legacyAddress, 0x69};
constexpr unsigned char whoAmIReg = 0x75;
constexpr unsigned char mpu6500Id = 0x70;
constexpr unsigned char mpu9250Id = 0x71;
constexpr unsigned char intPinCfgReg = 0x37;
constexpr unsigned char intPushPullActiveHighPulse = 0;
constexpr unsigned char fifoCountReg = 0x72;
constexpr unsigned short fifoRateHz = 50;
constexpr std::uint32_t i2cTimeoutMs = 25;
constexpr auto maxPackets = 4U;
constexpr unsigned char motionSensors = INV_XYZ_ACCEL | INV_XYZ_GYRO;

constexpr bool useDmp = CUBESAT_IMU_DMP;
constexpr unsigned short dmpFeatures = DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_TAP |
                                        DMP_FEATURE_SEND_RAW_ACCEL | DMP_FEATURE_SEND_RAW_GYRO |
                                        DMP_FEATURE_GYRO_CAL;
constexpr unsigned short sensorAxisOrientation = 0 | (1 << 3) | (2 << 6);
// Six signed 16-bit motion values, plus four Q30 components and gesture bytes in DMP mode.
constexpr auto packetBytes = useDmp ? 32U : 12U;

unsigned char imuAddress = legacyAddress;
bool busFailed;

std::uint16_t halAddress(unsigned char address) {
    const auto address7bit = address == legacyAddress ? imuAddress : address;
    return static_cast<std::uint16_t>(address7bit << 1);
}

int checkTransfer(HAL_StatusTypeDef status) {
    if (status != HAL_OK) {
        busFailed = true;
        return -1;
    }
    return 0;
}

bool findSensor(imu::Diagnostic &diag) {
    diag.whoAmI68 = 0;
    diag.whoAmI69 = 0;
    for (const auto address : imuAddresses) {
        unsigned char id{};
        if (HAL_I2C_Mem_Read(&hi2c1, static_cast<std::uint16_t>(address << 1), whoAmIReg,
                             I2C_MEMADD_SIZE_8BIT, &id, 1, i2cTimeoutMs) == HAL_OK) {
            if (address == 0x68) {
                diag.whoAmI68 = id;
            } else {
                diag.whoAmI69 = id;
            }
            if (id == mpu6500Id || id == mpu9250Id) {
                imuAddress = address;
                return true;
            }
        } else {
            diag.i2cError = HAL_I2C_GetError(&hi2c1);
        }
    }
    return false;
}

void recoverI2cBus() {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &gpio);

    for (int i = 0; i < 9; ++i) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; ++d) {
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; ++d) {
        }
    }
    // Issue STOP condition (SDA low -> SCL high -> SDA high).
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; ++d) {
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    for (volatile int d = 0; d < 200; ++d) {
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile int d = 0; d < 200; ++d) {
    }
}
} // namespace

extern "C" int Sensors_I2C_WriteRegister(unsigned char address, unsigned char reg,
                                         unsigned short length, const unsigned char *data) {
    // The HAL's blocking write API accepts a mutable pointer and only reads the buffer.
    return checkTransfer(HAL_I2C_Mem_Write(&hi2c1, halAddress(address), reg, I2C_MEMADD_SIZE_8BIT,
                                          const_cast<unsigned char *>(data), length, i2cTimeoutMs));
}

extern "C" int Sensors_I2C_ReadRegister(unsigned char address, unsigned char reg,
                                        unsigned short length, unsigned char *data) {
    return checkTransfer(HAL_I2C_Mem_Read(&hi2c1, halAddress(address), reg, I2C_MEMADD_SIZE_8BIT,
                                         data, length, i2cTimeoutMs));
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

namespace imu::motionDriver {

bool start(Diagnostic &diag) {
    busFailed = false;
    diag.i2cError = 0;
    diag.driverCode = 0;

    if (HAL_I2C_DeInit(&hi2c1) != HAL_OK) {
        diag.stage = "i2c_deinit";
        diag.i2cError = HAL_I2C_GetError(&hi2c1);
        return false;
    }
    recoverI2cBus();
    hi2c1.Init.ClockSpeed = 100000;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        diag.stage = "i2c_init";
        diag.i2cError = HAL_I2C_GetError(&hi2c1);
        return false;
    }
    if (!findSensor(diag)) {
        diag.stage = "find_sensor";
        return false;
    }
    if ((diag.driverCode = mpu_init(nullptr)) != 0) {
        diag.stage = "mpu_init";
        diag.i2cError = HAL_I2C_GetError(&hi2c1);
        return false;
    }
    if ((diag.driverCode = mpu_set_sensors(motionSensors)) != 0) {
        diag.stage = "mpu_set_sensors";
        return false;
    }
    if ((diag.driverCode = mpu_set_int_level(0)) != 0) {
        diag.stage = "int_level";
        return false;
    }
    busFailed = false;
    // The legacy polarity setter changes its cache only. apply it to the pin.
    if (Sensors_I2C_WriteRegister(legacyAddress, intPinCfgReg, 1, &intPushPullActiveHighPulse) != 0) {
        vTaskDelay(pdMS_TO_TICKS(10));
        busFailed = false;
        if (Sensors_I2C_WriteRegister(legacyAddress, intPinCfgReg, 1, &intPushPullActiveHighPulse) != 0) {
            diag.stage = HAL_I2C_IsDeviceReady(&hi2c1, halAddress(legacyAddress), 2, i2cTimeoutMs) == HAL_OK
                             ? "int_cfg_reg"
                             : "int_cfg_lost";
            diag.driverCode = -1;
            diag.i2cError = HAL_I2C_GetError(&hi2c1);
            return false;
        }
    }

    if constexpr (useDmp) {
        // The 6.12 reference enables tap to keep the IRQ at the selected FIFO rate.
        // Gesture callbacks are unused. Fusion uses the full scales from mpu_init().
        if ((diag.driverCode = dmp_load_motion_driver_firmware()) != 0) {
            diag.stage = "dmp_load";
            diag.i2cError = HAL_I2C_GetError(&hi2c1);
            return false;
        }
        if ((diag.driverCode = dmp_set_orientation(sensorAxisOrientation)) != 0) {
            diag.stage = "dmp_orient";
            return false;
        }
        if ((diag.driverCode = dmp_enable_feature(dmpFeatures)) != 0) {
            diag.stage = "dmp_feat";
            return false;
        }
        if ((diag.driverCode = dmp_set_fifo_rate(fifoRateHz)) != 0) {
            diag.stage = "dmp_rate";
            return false;
        }
        if ((diag.driverCode = mpu_set_dmp_state(1)) != 0 || busFailed) {
            diag.stage = "dmp_state";
            diag.i2cError = HAL_I2C_GetError(&hi2c1);
            return false;
        }
        diag.stage = "running";
        return true;
    }
    if ((diag.driverCode = mpu_set_sample_rate(fifoRateHz)) != 0 ||
        (diag.driverCode = mpu_configure_fifo(motionSensors)) != 0 || busFailed) {
        diag.stage = "raw_cfg";
        diag.i2cError = HAL_I2C_GetError(&hi2c1);
        return false;
    }
    diag.stage = "running";
    return true;
}

ReadResult readNewest(Sample &sample, Diagnostic &diag) {
    busFailed = false;
    // An IRQ can arrive with no complete packet, and DMP 6.12 also reports empty as an error.
    unsigned char count[2]{};
    if (Sensors_I2C_ReadRegister(legacyAddress, fifoCountReg, sizeof(count), count) != 0) {
        diag.stage = "fifo_count_err";
        diag.i2cError = HAL_I2C_GetError(&hi2c1);
        return ReadResult::fault;
    }
    const auto packetCount = ((static_cast<unsigned>(count[0]) << 8) | count[1]) / packetBytes;
    if (packetCount == 0) {
        return ReadResult::empty;
    }
    if (packetCount > maxPackets) {
        diag.stage = "fifo_overflow";
        diag.driverCode = static_cast<int>(packetCount);
        return ReadResult::fault;
    }

    unsigned char more{};
    for (unsigned packet = 0; packet < maxPackets; ++packet) {
        unsigned long driverReadMs{};
        if constexpr (useDmp) {
            long quat[4]{};
            short sensors{};
            constexpr auto expected = motionSensors | INV_WXYZ_QUAT;
            if ((diag.driverCode = dmp_read_fifo(sample.gyroCounts.data(), sample.accelCounts.data(),
                                                 quat, &driverReadMs, &sensors, &more)) != 0 ||
                (sensors & expected) != expected) {
                diag.stage = "dmp_read_fail";
                diag.i2cError = HAL_I2C_GetError(&hi2c1);
                return ReadResult::fault;
            }
            for (unsigned i = 0; i < sample.quaternionQ30.size(); ++i) {
                sample.quaternionQ30[i] = static_cast<std::int32_t>(quat[i]);
            }
        } else {
            unsigned char sensors{};
            if ((diag.driverCode = mpu_read_fifo(sample.gyroCounts.data(), sample.accelCounts.data(),
                                                 &driverReadMs, &sensors, &more)) != 0 ||
                (sensors & motionSensors) != motionSensors) {
                diag.stage = "raw_read_fail";
                diag.i2cError = HAL_I2C_GetError(&hi2c1);
                return ReadResult::fault;
            }
        }
        if (busFailed) {
            diag.stage = "i2c_bus_fail";
            diag.i2cError = HAL_I2C_GetError(&hi2c1);
            return ReadResult::fault;
        }
        if (more == 0) {
            sample.hasQuaternion = useDmp;
            return ReadResult::ready;
        }
    }
    diag.stage = "fifo_backlog";
    return ReadResult::fault;
}

} // namespace imu::motionDriver
