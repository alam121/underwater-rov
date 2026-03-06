#include "batman/devices/Imu.h"
#include <math.h>

namespace Batman
{

    // Precomputed scaling constants for better performance
    constexpr float ACCEL_SCALE = 16.0f / 32767.0f;
    constexpr float GYRO_SCALE = 2000.0f / 32767.0f;
    constexpr float QUAT_SCALE = 1.0f / 32767.0f;
    constexpr float RAD_TO_DEG_SCALE = 180.0f / M_PI;

    Imu::Imu(TwoWire &i2c_bus, uint8_t i2c_address)
        : _i2c_bus(i2c_bus), _i2c_address(i2c_address) {}

    bool Imu::init()
    {
        uint8_t buf_who[1];
        uint8_t buf_status[1];
        if (!readSensor(I2C_SLAVE_REG_WHO_AM_I, buf_who, 1))
        {
            Serial.println("IMU init failed: I2C read error");
            return false;
        }
        if (!readSensor(I2C_SLAVE_REG_STATUS, buf_status, 1))
        {
            Serial.println("IMU init failed: I2C read error");
            return false;
        }
        return buf_who[0] == 0xB1 && buf_status[0] == 0x80;
    }

    bool Imu::read(ImuData &data)
    {
        if (!readSensor(I2C_SLAVE_REG_C_ACC_X_LOW, _buf_comp, sizeof(_buf_comp)))
            return false;

        auto decode16 = [](uint8_t l, uint8_t h)
        { return (int16_t)((h << 8) | l); };

        // Accelerometer
        data.acc_x = decode16(_buf_comp[0], _buf_comp[1]) * ACCEL_SCALE;
        data.acc_y = decode16(_buf_comp[2], _buf_comp[3]) * ACCEL_SCALE;
        data.acc_z = decode16(_buf_comp[4], _buf_comp[5]) * ACCEL_SCALE;

        // Gyroscope
        data.gyro_x = decode16(_buf_comp[6], _buf_comp[7]) * GYRO_SCALE;
        data.gyro_y = decode16(_buf_comp[8], _buf_comp[9]) * GYRO_SCALE;
        data.gyro_z = decode16(_buf_comp[10], _buf_comp[11]) * GYRO_SCALE;

        // TODO: Magnetometer skipped for now

        // Read quaternion in a single transaction
        if (!readSensor(I2C_SLAVE_REG_QUATERNIAN_X_LOW, _buf_quat, sizeof(_buf_quat)))
            return false;

        data.quat_x = decode16(_buf_quat[0], _buf_quat[1]) * QUAT_SCALE;
        data.quat_y = decode16(_buf_quat[2], _buf_quat[3]) * QUAT_SCALE;
        data.quat_z = decode16(_buf_quat[4], _buf_quat[5]) * QUAT_SCALE;
        data.quat_w = decode16(_buf_quat[6], _buf_quat[7]) * QUAT_SCALE;

        // Correct for flipped IMU orientation
        correctFlippedIMUQuaternion(data.quat_w, data.quat_x, data.quat_y, data.quat_z);

        // Compute Euler angles with optimized conversion
        float qx = data.quat_x, qy = data.quat_y, qz = data.quat_z, qw = data.quat_w;

        float sinr_cosp = 2.0f * (qw * qx + qy * qz);
        float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
        data.euler.roll = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG_SCALE;

        float sinp = 2.0f * (qw * qy - qz * qx);
        data.euler.pitch = (fabsf(sinp) >= 1.0f) ? copysignf(90.0f, sinp) : asinf(sinp) * RAD_TO_DEG_SCALE;

        float siny_cosp = 2.0f * (qw * qz + qx * qy);
        float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
        data.euler.yaw = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG_SCALE;

        return true;
    }

    bool Imu::readSensor(uint8_t reg_add, uint8_t *buff, uint8_t len)
    {
        _i2c_bus.beginTransmission(_i2c_address);
        _i2c_bus.write(reg_add);
        if (_i2c_bus.endTransmission(false) != 0)
            return false;

        if (_i2c_bus.requestFrom(_i2c_address, len) != len)
            return false;

        for (uint8_t i = 0; i < len; i++)
            buff[i] = _i2c_bus.read();

        return true;
    }

    void Imu::correctFlippedIMUQuaternion(float &qw, float &qx, float &qy, float &qz)
    {
        float temp_qw = qw;
        float temp_qx = qx;
        qw = -qy;
        qx = -qz;
        qy = temp_qw;
        qz = temp_qx;
    }

} // namespace Batman
