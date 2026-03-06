#ifndef __IMU_H_INCLUDED__
#define __IMU_H_INCLUDED__

#include <Wire.h>

namespace Batman
{

    struct ImuData
    {
        float acc_x, acc_y, acc_z;
        float gyro_x, gyro_y, gyro_z;
        float quat_x, quat_y, quat_z, quat_w;
        struct EulerAngles
        {
            float roll;
            float pitch;
            float yaw;
        } euler;
    };

    class Imu
    {
    public:
        Imu(TwoWire &i2c_bus, uint8_t i2c_address);

        bool init();
        bool read(ImuData &data);

    private:
        void correctFlippedIMUQuaternion(float &qw, float &qx, float &qy, float &qz);
        TwoWire &_i2c_bus;
        uint8_t _i2c_address;

        uint8_t _buf_comp[18];
        uint8_t _buf_quat[8];

        enum
        {
            I2C_SLAVE_REG_WHO_AM_I = 0x01,
            I2C_SLAVE_REG_STATUS = 0x04,

            // Compensated data
            I2C_SLAVE_REG_C_ACC_X_LOW = 0x22,
            // sequential registers...
            I2C_SLAVE_REG_C_TEMPERATURE_HIGH = 0x35,

            // Quaternion
            I2C_SLAVE_REG_QUATERNIAN_X_LOW = 0x3C,
            I2C_SLAVE_REG_QUATERNIAN_W_HIGH = 0x43
        };

        bool readSensor(uint8_t reg_add, uint8_t *buff, uint8_t len);
    };

} // namespace Batman

#endif
