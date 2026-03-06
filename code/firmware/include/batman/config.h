#ifndef __CONFIG_H_INCLUDED__
#define __CONFIG_H_INCLUDED__

#include "Arduino.h"
#include <QNEthernet.h>
#include "batman/packet.h"

// =============================================================================
// Network Configuration
// =============================================================================
constexpr bool USE_DHCP = false;

// These settings are used only if USE_DHCP is false.
inline const uint8_t MAC_ADDRESS[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
inline IPAddress STATIC_IP(192, 168, 2, 11);
inline IPAddress SUBNET(255, 255, 255, 0);
inline IPAddress GATEWAY(192, 168, 2, 1);
inline IPAddress DNS_SERVER(8, 8, 8, 8);

// These settings are always used.
inline IPAddress DESTINATION_IP(192, 168, 2, 1);
inline const uint16_t RECEIVE_PORT = 1560;
inline const uint16_t SEND_PORT = 1561;

// =============================================================================
// Pin Configuration
// =============================================================================
constexpr uint8_t BUILTIN_LED_PIN = 13;
constexpr uint8_t LEAK_PIN = 14;

// Servo PWM Pins
constexpr uint8_t SERVO1_PWM_PIN = 4; //
constexpr uint8_t SERVO2_PWM_PIN = 3; // 3
constexpr uint8_t SERVO3_PWM_PIN = 5; //
constexpr uint8_t SERVO4_PWM_PIN = 2; // 2
// constexpr uint8_t SERVO5_PWM_PIN = 6;

// Servo Analog Feedback Pins (currently unused in code but defined for completeness)
constexpr uint8_t SERVO1_ANALOG_PIN = A10;
constexpr uint8_t SERVO2_ANALOG_PIN = A11;
constexpr uint8_t SERVO3_ANALOG_PIN = A12;
constexpr uint8_t SERVO4_ANALOG_PIN = A13;
constexpr uint8_t SERVO5_ANALOG_PIN = A17;

// =============================================================================
// Sensor & Device Configuration
// =============================================================================
// MS5837 Depth Sensor
constexpr float FLUID_DENSITY_SEAWATER = 1029; // kg/m^3

// myAHRS+ IMU
constexpr uint8_t MYAHRS_I2C_ADDRESS = 0x20;

// DVL
constexpr unsigned long DVL_SERIAL_BAUD = 115200;

// =============================================================================
// Data Packet size
// =============================================================================
constexpr size_t PACKET_SIZE_OUT = sizeof(Batman::OutPacket);

// =============================================================================
// PID Controller Tuning Parameters
// =============================================================================
// Roll stabilization
constexpr double KP_ROLL = 0.001;
constexpr double KI_ROLL = 0.001;
constexpr double KD_ROLL = 0.01;

// Pitch stabilization (inner loop)
constexpr double KP_PITCH = 0.0;
constexpr double KI_PITCH = 0.0;
constexpr double KD_PITCH = 0.0;

// Depth control (outer loop)
constexpr double KP_DEPTH = 0.0;
constexpr double KI_DEPTH = 0.0;
constexpr double KD_DEPTH = 0.0;

// Yaw stabilization
constexpr double KP_YAW = 0.0;
constexpr double KI_YAW = 0.0;
constexpr double KD_YAW = 0.0;

// =============================================================================
// Control Effectiveness Matrix Parameters
// =============================================================================
// Vehicle physical properties
constexpr float VEHICLE_MASS = 10.0f; // kg
constexpr float VEHICLE_IXX = 0.5f;   // Roll moment of inertia (kg*m²)
constexpr float VEHICLE_IYY = 1.0f;   // Pitch moment of inertia (kg*m²)
constexpr float VEHICLE_IZZ = 1.0f;   // Yaw moment of inertia (kg*m²)

// Hydrodynamic parameters
constexpr float DYNAMIC_PRESSURE_FACTOR = 0.5f * 1029.0f; // 0.5 * ρ (seawater density)
constexpr float VELOCITY_SCALE_CONSTANT = 0.5f;           // Velocity scaling for effectiveness
constexpr float MIN_VELOCITY_FACTOR = 0.1f;               // Minimum velocity factor

// Rudder parameters (areas in cm²)
constexpr float RUDDER_AREA_TOP_LEFT = 50.0f;
constexpr float RUDDER_AREA_TOP_RIGHT = 50.0f;
constexpr float RUDDER_AREA_BOTTOM_LEFT = 50.0f;
constexpr float RUDDER_AREA_BOTTOM_RIGHT = 50.0f;
constexpr float RUDDER_CL = 1.2f;          // Lift coefficient
constexpr float FINITE_SPAN_FACTOR = 0.8f; // Finite span efficiency

// Wake reduction factors
constexpr float WAKE_REDUCTION_TOP = 0.7f;
constexpr float WAKE_REDUCTION_BOTTOM = 0.5f;

// Lever arms (distance from CG to control surface in meters)
constexpr float LEVER_ARM_YAW = 0.3f;   // Horizontal lever arm
constexpr float LEVER_ARM_PITCH = 0.2f; // Vertical lever arm
constexpr float LEVER_ARM_ROLL = 0.4f;  // Lateral lever arm

// Control limits
constexpr float MAX_RUDDER_DEFLECTION = 0.5f; // radians (about 28.6 degrees)

#endif // __CONFIG_H_INCLUDED__
