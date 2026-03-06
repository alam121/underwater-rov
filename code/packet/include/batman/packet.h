
#ifndef __BATMAN_PACKET_H_INCLUDED__
#define __BATMAN_PACKET_H_INCLUDED__

#include <stdint.h>

namespace Batman
{

    // Controller input packet sent from ROS -> Teensy (servo-style)
    // Layout: 1 byte header (0x02), 4 byte timestamp (ms), 5 floats for servo inputs, 4 byte sync
    struct InPacket
    {
        uint8_t header;        // 0x02
        uint32_t time;         // ms
        float axis1;           // Yaw / servo1
        float axis2;           // Pitch / servo2
        float axis3;           // Roll / servo3
        uint16_t buttons_mask; // bitmask (bit i -> button i) for buttons 0..15
        uint32_t sync;
    } __attribute__((packed));

    struct OutPacket
    {
        uint8_t header;            // 1 byte - Packet identifier (0xAA)
        uint8_t version;           // 1 byte - Protocol version
        int16_t ax, ay, az;        // 6 bytes - Accel in milli-g (±32g range, 1mg resolution)
        int16_t wx, wy, wz;        // 6 bytes - Gyro in deci-deg/s (±3276 deg/s, 0.1 deg/s resolution)
        int16_t q1, q2, q3, q4;    // 8 bytes - Quaternion scaled by 10000 (±3.2767 range)
        int16_t depth;             // 2 bytes - Depth in cm (±327m range, 1cm resolution)
        int16_t temperature;       // 2 bytes - Temp in centi-degrees (±327°C, 0.01°C resolution)
        uint16_t ping_distance_mm; // 2 bytes - Ping distance in mm (0-65m range, 1mm resolution)
        uint8_t ping_confidence;   // 1 byte - Ping confidence (0-100%)
        uint8_t leak;              // 1 byte - Leak detected flag
        // DVL velocities sent as scaled integers (mm/s) to avoid float wire-format
        // 3 x int32_t = 12 bytes (same space as legacy floats)
        int32_t dvl_vx_mmps, dvl_vy_mmps, dvl_vz_mmps;    // velocities in mm/s (signed)
        uint16_t dvl_altitude;                            // 2 bytes - DVL altitude in mm (0-65m range, 1mm resolution)
        uint16_t dvl_fom;                                 // 2 bytes - DVL figure of merit in mm/s (0-65m/s, 1mm/s resolution)
        uint8_t dvl_valid;                                // 1 byte - DVL velocity valid flag (1=yes, 0=no)
        uint8_t dvl_status;                               // 1 byte - DVL status bitmask
        uint32_t dvl_time_ms;                             // 4 bytes - DVL time of validity in ms
        int16_t dr_x_cm, dr_y_cm, dr_z_cm;                // 6 bytes - Dead reckoning position in cm
        int16_t dr_roll_cdeg, dr_pitch_cdeg, dr_yaw_cdeg; // 6 bytes - Dead reckoning orientation in centi-degrees
        uint32_t dr_time_ms;                              // 4 bytes - Dead reckoning time in ms
        int16_t desired_pitch_cmd;                        // 2 bytes - Desired pitch command in centi-degrees (scale=100, signed)
        uint8_t pid_status;                               // 1 byte - PID status bitmask (roll=bit0, depth=bit1, pitch=bit2, yaw=bit3)
        uint16_t checksum;                                // 2 bytes - Simple checksum for validation
    } __attribute__((packed));                            // Ensure no padding

    struct JoystickInput
    {
        volatile float roll;
        volatile float pitch;
        volatile float yaw;
        volatile uint16_t buttons_mask{0};
    };

    // Button mask bit definitions (bit i -> button i in buttons_mask)
    // These constants are used by both ROS-side code and the Teensy firmware
    // to agree on which button toggles which controller.
    static constexpr uint16_t BUTTON_ROLL_ENABLE = (1u << 0);
    static constexpr uint16_t BUTTON_ROLL_DISABLE = (1u << 1);
    static constexpr uint16_t BUTTON_DEPTH_ENABLE = (1u << 3);
    static constexpr uint16_t BUTTON_DEPTH_DISABLE = (1u << 4);
    static constexpr uint16_t BUTTON_PITCH_ENABLE = (1u << 6);
    static constexpr uint16_t BUTTON_PITCH_DISABLE = (1u << 7);
    static constexpr uint16_t BUTTON_YAW_ENABLE = (1u << 15);
    static constexpr uint16_t BUTTON_YAW_DISABLE = (1u << 11);

    // PID parameter packet sent from ROS -> Teensy
    // Layout: 1 byte identifier (0x01=roll,0x02=depth,0x03=pitch), 3 floats: P, I, D
    struct PIDPacket
    {
        uint8_t id; // identifier for which PID to update
        float p;
        float i;
        float d;
    } __attribute__((packed));

    static_assert(sizeof(PIDPacket) == 1 + 3 * sizeof(float), "Batman::PIDPacket unexpected size");

    // Well-known packet identifier values used on the UDP wire
    // PID packet ids (ROS -> Teensy)
    static constexpr uint8_t PID_ID_ROLL = 0x01;
    static constexpr uint8_t PID_ID_DEPTH = 0x02;
    static constexpr uint8_t PID_ID_PITCH = 0x03;
    static constexpr uint8_t PID_ID_YAW = 0x04;

    // Simple setpoint packet ids (id + float)
    static constexpr uint8_t SETPOINT_ID_DEPTH = 0x10;
    static constexpr uint8_t SETPOINT_ID_PITCH = 0x11;
    static constexpr uint8_t SETPOINT_ID_ROLL = 0x12;
    static constexpr uint8_t SETPOINT_ID_YAW = 0x13;

    // Simple setpoint packet sent from ROS -> Teensy
    // Layout: 1 byte identifier (0x10=depth,0x11=pitch,0x12=roll), 1 float value
    struct SetpointPacket
    {
        uint8_t id; // identifier for which setpoint
        float value;
    } __attribute__((packed));

    static_assert(sizeof(SetpointPacket) == 1 + sizeof(float), "Batman::SetpointPacket unexpected size");

} // namespace Batman
#endif