#ifndef __ACTUATOR_MANAGER_H_INCLUDED__
#define __ACTUATOR_MANAGER_H_INCLUDED__

#include "config.h"
#include "batman/packet.h"
#include "batman/devices/Imu.h"
#include "batman/devices/DepthSensor.h"
#include "Servo.h"
#include <eigen.h>
#include <Eigen/LU>
#include <PID_v1.h>
#include <functional>

namespace Batman
{

    class ActuatorManager
    {
    public:
        ActuatorManager();
        // runtime setters for simple setpoints
        void setPitchSetpoint(float pitch_deg);
        void setRollSetpoint(float roll);
        void setYawSetpoint(float yaw_deg);
        // Simple getters so other modules can read current PID gains/setpoints
        struct PIDGains
        {
            double p;
            double i;
            double d;
        };

        PIDGains getRollPIDGains() const;
        PIDGains getPitchPIDGains() const;
        PIDGains getDepthPIDGains() const;
        PIDGains getYawPIDGains() const;

        // Access current setpoints
        float getDepthSetpoint() const;
        double getRollSetpoint() const;
        double getPitchSetpoint() const;
        double getYawSetpoint() const;
        // Return the current pitch PID output (normalized command, typically -1..1)
        double getPitchOutput() const;
        // Return the current desired pitch angle (degrees) produced by depth controller
        double getDesiredPitchAngle() const;
        // Runtime setters for PID gains. These update the stored gains and
        // reconfigure the underlying PID objects immediately.
        void setRollPIDGains(double kp, double ki, double kd);
        void setPitchPIDGains(double kp, double ki, double kd);
        void setDepthPIDGains(double kp, double ki, double kd);
        void setYawPIDGains(double kp, double ki, double kd);
        // Convenience helpers for applying incoming network packets directly
        // from NetworkManager/VehicleManager. The packet id decides which
        // PID or setpoint to update.
        void applyPIDPacket(const Batman::PIDPacket &pkt);
        void applySetpoint(uint8_t id, float value);
        void init();
        void update(const JoystickInput &joystick,
                    const ImuData &imu_data,
                    const DepthData &depth_data,
                    bool depth_hold = false,
                    float target_depth = 0.0,
                    float operating_velocity = 1.0f,
                    bool roll_pid_enable = false);
        void setNeutral();
        void setDepthTarget(float depth_m); // TODO: think of better way (joystick ?)
        bool _rollPIDEnabled = false;
        bool _pitchPIDEnabled = false;
        bool _depthPIDEnabled = false;
        bool _yawPIDEnabled = false;

        // Handlers that allow higher-level networking/vehicle code to forward
        // raw packet payloads directly to the actuator manager.
        // These simply dispatch by id and call the appropriate setter above.
        // (applyPIDPacket is declared once earlier; applySetpoint uses id+float)

        // Helper to test joystick button bits (bit i -> button i)
        static inline bool joystickButton(const JoystickInput &joystick, unsigned int idx)
        {
            if (idx >= 8)
                return false;
            return (static_cast<uint8_t>(joystick.buttons_mask) & (1u << idx)) != 0;
        }

    private:
        void buildControlEffectivenessMatrix(float velocity);
        bool activateRollPID(bool enable);
        bool activatePitchPID(bool enable);
        bool activateDepthPID(bool enable);
        bool activateYawPID(bool enable);
        bool _activatePID(PID &pid, bool &enabled_flag, double &output_ref, bool enable, const char *pid_name);
        bool _tryHandleSpecialSetpoint(float value, std::function<void(bool)> enableFunc, const char *name);

        Servo _servos[4];
        Eigen::Matrix<float, 4, 3> _control_matrix;
        Eigen::Matrix<float, 4, 3> _servo_sign_matrix; // Sign convention: +1 or -1 for each servo axis

        float _last_operating_velocity = 0.0f;

        // TODO, for pids, think of float, and better way to  handle run time tuning
        double _rollSetpoint{0.0}, _rollInput{0.0}, _rollOutput{0.0};
        double _Kp_roll{KP_ROLL}, _Ki_roll{KI_ROLL}, _Kd_roll{KD_ROLL};
        PID _rollPID;

        double _pitchSetpoint{0.0}, _pitchInput{0.0}, _pitchOutput{0.0};
        // Internal storage for the pitch PID's computed output. The PID
        // library will write to this variable; `_pitchOutput` is used to
        // represent the desired pitch angle (setpoint) or the depth-produced
        // pitch command when in cascaded mode so it can be published/tracked.
        double _pitchPIDOutInternal{0.0};
        double _Kp_pitch{KP_PITCH}, _Ki_pitch{KI_PITCH}, _Kd_pitch{KD_PITCH};
        PID _pitchPID;

        double _depthSetpoint{0.0}, _depthInput{0.0}, _depthOutput{0.0};
        double _Kp_depth{KP_DEPTH}, _Ki_depth{KI_DEPTH}, _Kd_depth{KD_DEPTH};
        PID _depthPID;

        double _yawSetpoint{0.0}, _yawInput{0.0}, _yawOutput{0.0};
        double _Kp_yaw{KP_YAW}, _Ki_yaw{KI_YAW}, _Kd_yaw{KD_YAW};
        PID _yawPID;

        static constexpr float MAX_MANUAL_PITCH_DEG = 100.0f;
        static constexpr float JOY_PITCH_DEADBAND = 0.05f;

        int _last_pwm[4] = {1500, 1500, 1500, 1500};
        // Last joystick buttons mask for edge detection
        uint16_t _last_buttons_mask = 0;
        // Depth PID enabled flag controlled via joystick buttons
        // Last computed desired pitch angle (degrees) produced by depth PID cascade
        double _desiredPitchDeg{0.0};

        void _setPIDGains(PID &pid, double &kp_ref, double &ki_ref, double &kd_ref, double kp, double ki, double kd, const char *pid_name);
    };

} // namespace Batman
#endif
