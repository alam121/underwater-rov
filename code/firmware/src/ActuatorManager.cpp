#include "batman/ActuatorManager.h"
#include "batman/Logger.h"
#include <cmath>
#include <iostream>
#include <functional>

namespace Batman
{

    ActuatorManager::ActuatorManager()
        : _rollPID(&_rollInput, &_rollOutput, &_rollSetpoint, _Kp_roll, _Ki_roll, _Kd_roll, DIRECT),
          // NOTE: PID library writes to the provided output pointer. We use
          // an internal variable for the PID output so `_pitchOutput` can be
          // repurposed to represent the desired pitch angle (setpoint or
          // depth-produced pitch command) for monitoring in the network.
          _pitchPID(&_pitchInput, &_pitchPIDOutInternal, &_pitchSetpoint, _Kp_pitch, _Ki_pitch, _Kd_pitch, REVERSE),
          _depthPID(&_depthInput, &_depthOutput, &_depthSetpoint, _Kp_depth, _Ki_depth, _Kd_depth, DIRECT),
          _yawPID(&_yawInput, &_yawOutput, &_yawSetpoint, _Kp_yaw, _Ki_yaw, _Kd_yaw, DIRECT)
    {
        // ===== SERVO SIGN CONVENTION MATRIX =====
        // This matrix defines which direction each servo deflects for positive roll/pitch/yaw commands
        // Each row is one servo [roll_sign, pitch_sign, yaw_sign]
        // Change signs here to reverse servo direction in real life
        // +1 = positive command moves servo in positive direction
        // -1 = positive command moves servo in negative direction (reversed)
        //
        // Servo layout (looking forward):
        //     Servo 1 (top-left)     Servo 2 (top-right)
        //     Servo 3 (bottom-left)  Servo 4 (bottom-right)
        //
        // Coordinate system (right-hand rule):
        // Roll (column 0): positive = right wing down
        // Pitch (column 1): positive = nose up
        // Yaw (column 2): positive = CCW rotation looking down

        // Note: rows are ordered [roll, pitch, yaw] now. These values were
        // permuted from the previous [yaw, pitch, roll] layout to preserve
        // the original physical sign convention for each servo.
        _servo_sign_matrix << -1, -1, +1, // Servo 1 (top-left)
            -1, +1, +1,                   // Servo 2 (top-right)
            -1, -1, -1,                   // Servo 3 (bottom-left)
            -1, +1, -1;                   // Servo 4 (bottom-right);
    }

    void ActuatorManager::_setPIDGains(PID &pid, double &kp_ref, double &ki_ref, double &kd_ref, double kp, double ki, double kd, const char *pid_name)
    {
        kp_ref = kp;
        ki_ref = ki;
        kd_ref = kd;
        pid.SetTunings(kp_ref, ki_ref, kd_ref);
        LOG_INFO_F(Module::ACTUATOR, "%s PID gains updated: Kp=%.6f Ki=%.6f Kd=%.6f", pid_name, kp_ref, ki_ref, kd_ref);
    }

    void ActuatorManager::setRollPIDGains(double kp, double ki, double kd)
    {
        _setPIDGains(_rollPID, _Kp_roll, _Ki_roll, _Kd_roll, kp, ki, kd, "Roll");
    }

    void ActuatorManager::setPitchPIDGains(double kp, double ki, double kd)
    {
        _setPIDGains(_pitchPID, _Kp_pitch, _Ki_pitch, _Kd_pitch, kp, ki, kd, "Pitch");
    }

    void ActuatorManager::setDepthPIDGains(double kp, double ki, double kd)
    {
        _setPIDGains(_depthPID, _Kp_depth, _Ki_depth, _Kd_depth, kp, ki, kd, "Depth");
    }

    void ActuatorManager::setYawPIDGains(double kp, double ki, double kd)
    {
        _setPIDGains(_yawPID, _Kp_yaw, _Ki_yaw, _Kd_yaw, kp, ki, kd, "Yaw");
    }

    void ActuatorManager::setPitchSetpoint(float pitch_deg)
    {
        _pitchSetpoint = pitch_deg;
        // Keep the reported desired pitch angle in sync with the setpoint so
        // telemetry reflects the latest commanded pitch even when the PID is
        // not currently active.
        _desiredPitchDeg = static_cast<double>(pitch_deg);
        LOG_INFO_F(Module::ACTUATOR, "Pitch setpoint updated: %.3f deg", pitch_deg);
    }

    void ActuatorManager::setRollSetpoint(float roll)
    {
        _rollSetpoint = roll;
        LOG_INFO_F(Module::ACTUATOR, "Roll setpoint updated: %.6f", roll);
    }

    void ActuatorManager::setYawSetpoint(float yaw_deg)
    {
        _yawSetpoint = yaw_deg;
        LOG_INFO_F(Module::ACTUATOR, "Yaw setpoint updated: %.3f deg", yaw_deg);
    }

    ActuatorManager::PIDGains ActuatorManager::getRollPIDGains() const
    {
        return PIDGains{_Kp_roll, _Ki_roll, _Kd_roll};
    }

    ActuatorManager::PIDGains ActuatorManager::getPitchPIDGains() const
    {
        return PIDGains{_Kp_pitch, _Ki_pitch, _Kd_pitch};
    }

    ActuatorManager::PIDGains ActuatorManager::getDepthPIDGains() const
    {
        return PIDGains{_Kp_depth, _Ki_depth, _Kd_depth};
    }

    ActuatorManager::PIDGains ActuatorManager::getYawPIDGains() const
    {
        return PIDGains{_Kp_yaw, _Ki_yaw, _Kd_yaw};
    }

    float ActuatorManager::getDepthSetpoint() const
    {
        return static_cast<float>(_depthSetpoint);
    }

    double ActuatorManager::getRollSetpoint() const
    {
        return _rollSetpoint;
    }

    double ActuatorManager::getPitchSetpoint() const
    {
        return _pitchSetpoint;
    }

    double ActuatorManager::getYawSetpoint() const
    {
        return _yawSetpoint;
    }

    double ActuatorManager::getPitchOutput() const
    {
        return _pitchOutput;
    }

    double ActuatorManager::getDesiredPitchAngle() const
    {
        return _desiredPitchDeg;
    }

    void ActuatorManager::init()
    {
        LOG_INFO_MOD(Module::ACTUATOR, "Initializing ActuatorManager...");
        _servos[0].attach(SERVO1_PWM_PIN);
        _servos[1].attach(SERVO2_PWM_PIN);
        _servos[2].attach(SERVO3_PWM_PIN);
        _servos[3].attach(SERVO4_PWM_PIN);

        _rollPID.SetMode(AUTOMATIC);
        _rollPID.SetOutputLimits(-1.0, 1.0);

        _pitchPID.SetMode(AUTOMATIC);
        _pitchPID.SetOutputLimits(-1.0, 1.0);

        _depthPID.SetMode(AUTOMATIC);
        _depthPID.SetOutputLimits(-MAX_MANUAL_PITCH_DEG, MAX_MANUAL_PITCH_DEG); // outputs pitch deg

        _yawPID.SetMode(AUTOMATIC);
        _yawPID.SetOutputLimits(-1.0, 1.0);

        setNeutral();
        LOG_INFO_MOD(Module::ACTUATOR, "  Actuators initialized.");
    }

    void ActuatorManager::setDepthTarget(float depth_m)
    {
        _depthSetpoint = depth_m;
    }

    void ActuatorManager::update(const JoystickInput &joystick,
                                 const ImuData &imu_data,
                                 const DepthData &depth_data,
                                 bool depth_hold,
                                 float target_depth,
                                 float operating_velocity,
                                 bool roll_pid_enable)
    {

        // Respect external roll enable flag, then allow joystick buttons to
        // override via edge-detected presses. The caller (VehicleManager)
        // may pass the current _rollPIDEnabled value again; keep that as
        // the baseline. Do NOT unconditionally overwrite the persisted
        // enabled state every update cycle — only change when the caller
        // explicitly requests a different state. This prevents an external
        // caller that passes 'false' each cycle from immediately cancelling
        // a one-shot enable requested via setpoint or button.
        if (roll_pid_enable != _rollPIDEnabled)
        {
            activateRollPID(roll_pid_enable);
        }
        // Preserve depth PID enabled flag here; it will be toggled via
        // button presses or via setpoint packets handled elsewhere.

        // Edge detect button presses to toggle controllers. Button mapping:
        // bit0 (1<<0) => enable ROLL
        // bit1 (1<<1) => disable ROLL
        // bit2 (1<<2) => enable DEPTH
        // bit3 (1<<3) => disable DEPTH
        uint16_t current_buttons = joystick.buttons_mask;
        uint16_t newly_pressed = (uint16_t)(current_buttons & (~_last_buttons_mask));

        if (newly_pressed & Batman::BUTTON_ROLL_ENABLE)
        {
            activateRollPID(true);
        }
        if (newly_pressed & Batman::BUTTON_ROLL_DISABLE)
        {
            activateRollPID(false);
        }
        if (newly_pressed & Batman::BUTTON_DEPTH_ENABLE)
        {
            activateDepthPID(true);
        }
        if (newly_pressed & Batman::BUTTON_DEPTH_DISABLE)
        {
            activateDepthPID(false);
        }

        // New: support pitch PID enable/disable via joystick buttons
        // Bit4 (1<<4 == 16) => enable PITCH
        // Bit5 (1<<5 == 32) => disable PITCH
        if (newly_pressed & Batman::BUTTON_PITCH_ENABLE)
        {
            activatePitchPID(true);
        }
        if (newly_pressed & Batman::BUTTON_PITCH_DISABLE)
        {
            activatePitchPID(false);
        }

        // Yaw PID enable/disable via joystick buttons
        // Bit6 (1<<6 == 64) => enable YAW
        // Bit7 (1<<7 == 128) => disable YAW
        if (newly_pressed & Batman::BUTTON_YAW_ENABLE)
        {
            activateYawPID(true);
        }
        if (newly_pressed & Batman::BUTTON_YAW_DISABLE)
        {
            activateYawPID(false);
        }

        // store for next iteration
        _last_buttons_mask = current_buttons;

        // Build control matrix if velocity changed
        if (fabsf(operating_velocity - _last_operating_velocity) > 0.01f)
        {
            buildControlEffectivenessMatrix(operating_velocity);
            _last_operating_velocity = operating_velocity;
        }

        float depth_pitch_deg = 0.0f;

        // Depth hold is active if the caller asked for it OR if the joystick
        // enabled the depth PID via button toggle.
        const bool depth_hold_active = depth_hold || _depthPIDEnabled;

        if (depth_hold_active)
        {
            // If caller provided a target_depth (>0) prefer it, otherwise use
            // the previously-set depth target (setDepthTarget may be used).
            // _depthSetpoint = target_depth;
            if (target_depth > 0.0f)
            {
                _depthSetpoint = target_depth;
            }
            // LOG_INFO_F(Module::ACTUATOR, "Depth Hold Active: Target Depth = %.2f m", static_cast<float>(_depthSetpoint));
            _depthInput = depth_data.depth;
            _depthPID.Compute();
            depth_pitch_deg = static_cast<float>(_depthOutput);
        }

        // Pitch PID: operate either cascaded from Depth PID (when Depth PID is
        // active) or independently using an externally-provided/set setpoint.
        if (_pitchPIDEnabled)
        {
            // If depth hold is active AND the depth PID is enabled, operate
            // in cascaded mode: the depth PID produces a pitch command which
            // becomes the pitch PID's setpoint. We also expose that depth-
            // produced pitch via `_pitchOutput` so it can be published/recorded.
            if (depth_hold_active && _depthPIDEnabled)
            {
                _pitchSetpoint = depth_pitch_deg;
                _desiredPitchDeg = static_cast<double>(depth_pitch_deg);
                // Expose depth-produced pitch command as the "desired" value
                // so external monitoring sees what pitch the pitch-loop is
                // being commanded to track.
                _pitchOutput = static_cast<double>(depth_pitch_deg);
            }
            else
            {
                // Independent pitch mode: keep the stored setpoint (from ROS
                // setpoints or initialization on enable). Expose this as the
                // desired pitch angle for monitoring.
                _desiredPitchDeg = static_cast<double>(_pitchSetpoint);
                _pitchOutput = static_cast<double>(_pitchSetpoint);
            }

            // Use inverted IMU pitch as the measured input (matching prior logic)
            _pitchInput = imu_data.euler.pitch;
            // LOG_DEBUG_F(Module::ACTUATOR, "Pitch PID: Setpoint=%.3f, Input=%.3f", _pitchSetpoint, _pitchInput);
            // Compute PID into the internal output variable.
            _pitchPID.Compute();
        }
        else
        {
            // PID disabled: zero the internal controller output and expose the
            // desired pitch (setpoint) for monitoring.
            _pitchPIDOutInternal = 0.0;
            _pitchOutput = static_cast<double>(_pitchSetpoint);
        }

        if (_rollPIDEnabled)
        {
            if (fabsf(joystick.roll) > JOY_PITCH_DEADBAND)
            {
                _rollSetpoint = joystick.roll;
            }
            _rollInput = imu_data.euler.roll;

            _rollPID.Compute();
        }
        else
        {
            _rollOutput = 0.0;
        }

        if (_yawPIDEnabled)
        {
            if (fabsf(joystick.yaw) > JOY_PITCH_DEADBAND)
            {
                _yawSetpoint = imu_data.euler.yaw;
            }
            _yawInput = imu_data.euler.yaw;

            _yawPID.Compute();
        }
        else
        {
            _yawOutput = 0.0;
        }

        // Select command for each axis. Joystick takes precedence when outside
        // the deadband. When joystick is neutral, allow the PID to command
        // the control axes directly so the PID drives the rudders via the
        // control effectiveness matrix.
        const float roll_cmd = joystick.roll + static_cast<float>(_rollOutput);
        // The final command is the SUM of the pilot's feedforward (joystick)
        // and the PID's feedback (correctional) command.
        // The servo command must use the PID's computed correction. This is
        // stored in `_pitchPIDOutInternal` (the PID library writes there).
        const float pitch_cmd = joystick.pitch + static_cast<float>(_pitchPIDOutInternal);
        // LOG_DEBUG_F(Module::ACTUATOR, "Pitch Command: Joystick=%.3f, PID=%.3f, Total=%.3f", joystick.pitch, static_cast<float>(_pitchPIDOutInternal), pitch_cmd);

        // Yaw command combines joystick input with PID correction
        const float yaw_cmd = joystick.yaw + static_cast<float>(_yawOutput);

        Eigen::Vector3f cmd_vector(roll_cmd, pitch_cmd, yaw_cmd);

        // Debug print axes commands
        // LOG_DEBUG_F(Module::ACTUATOR, "Axes commands: Roll=%.3f, Pitch=%.3f, Yaw=%.3f", roll_cmd, pitch_cmd, yaw_cmd);

        Eigen::Vector4f servo_commands = _control_matrix * cmd_vector;

        // Clamp servo commands to [-1, 1] to prevent saturation
        servo_commands = servo_commands.cwiseMax(-1.0f).cwiseMin(1.0f);

        constexpr int PWM_NEUTRAL = 1500;
        constexpr int PWM_RANGE = 500;

        for (int i = 0; i < 4; i++)
        {
            int val = PWM_NEUTRAL + static_cast<int>(servo_commands[i] * PWM_RANGE);
            if (val != _last_pwm[i])
            {
                _servos[i].writeMicroseconds(val);
                _last_pwm[i] = val;
            }
        }
    }

    void ActuatorManager::setNeutral()
    {
        for (int i = 0; i < 4; ++i)
        {
            _servos[i].writeMicroseconds(1500);
        }
    }

} // namespace Batman

// Apply a PIDPacket received from the network. This method centralizes
// mapping of packet id -> which PID to update and performs the update
// using the existing runtime setters.
void Batman::ActuatorManager::applyPIDPacket(const Batman::PIDPacket &pkt)
{
    // Basic validation: check finite numbers before applying
    if (!std::isfinite(pkt.p) || !std::isfinite(pkt.i) || !std::isfinite(pkt.d))
    {
        LOG_WARN_F(Module::ACTUATOR, "Received non-finite PID gains, ignoring (id=0x%02X)", pkt.id);
        return;
    }

    switch (pkt.id)
    {
    case Batman::PID_ID_ROLL:
        setRollPIDGains(static_cast<double>(pkt.p), static_cast<double>(pkt.i), static_cast<double>(pkt.d));
        break;
    case Batman::PID_ID_DEPTH:
        setDepthPIDGains(static_cast<double>(pkt.p), static_cast<double>(pkt.i), static_cast<double>(pkt.d));
        break;
    case Batman::PID_ID_PITCH:
        setPitchPIDGains(static_cast<double>(pkt.p), static_cast<double>(pkt.i), static_cast<double>(pkt.d));
        break;
    case Batman::PID_ID_YAW:
        setYawPIDGains(static_cast<double>(pkt.p), static_cast<double>(pkt.i), static_cast<double>(pkt.d));
        break;
    default:
        LOG_WARN_F(Module::ACTUATOR, "Received PID packet with unknown id: 0x%02X", pkt.id);
        break;
    }
}

// Apply a simple setpoint packet: id + float. This maps the id to the
// correct setpoint setter.
void Batman::ActuatorManager::applySetpoint(uint8_t id, float value)
{
    switch (id)
    {
    case Batman::SETPOINT_ID_DEPTH:
        if (std::isnan(value))
        {
            LOG_WARN_MOD(Module::ACTUATOR, "Received NaN depth setpoint, ignoring");
        }
        else if (_tryHandleSpecialSetpoint(value, [this](bool en)
                                           { activateDepthPID(en); }, "Depth"))
        {
        }
        else
        {
            setDepthTarget(value);
            LOG_INFO_F(Module::ACTUATOR, "Applied depth setpoint: %.2f m", value);
        }
        break;
    case Batman::SETPOINT_ID_PITCH:
        setPitchSetpoint(value);
        LOG_INFO_F(Module::ACTUATOR, "Applied pitch setpoint: %.2f", value);
        break;
    case Batman::SETPOINT_ID_ROLL:
        if (std::isnan(value))
        {
            LOG_WARN_MOD(Module::ACTUATOR, "Received NaN roll setpoint, ignoring");
        }
        else if (_tryHandleSpecialSetpoint(value, [this](bool en)
                                           { activateRollPID(en); }, "Roll"))
        {
        }
        else
        {
            setRollSetpoint(static_cast<double>(value));
            LOG_INFO_F(Module::ACTUATOR, "Applied roll setpoint: %.2f", value);
        }
        break;
    case Batman::SETPOINT_ID_YAW:
        if (std::isnan(value))
        {
            LOG_WARN_MOD(Module::ACTUATOR, "Received NaN yaw setpoint, ignoring");
        }
        else if (_tryHandleSpecialSetpoint(value, [this](bool en)
                                           { activateYawPID(en); }, "Yaw"))
        {
        }
        else
        {
            setYawSetpoint(value);
            LOG_INFO_F(Module::ACTUATOR, "Applied yaw setpoint: %.2f", value);
        }
        break;
    default:
        LOG_WARN_F(Module::ACTUATOR, "Unknown setpoint id: 0x%02X", id);
        break;
    }
}

void Batman::ActuatorManager::buildControlEffectivenessMatrix(float velocity)
{
    // ===== PHYSICALLY-BASED HYDRODYNAMIC CONTROL EFFECTIVENESS MATRIX =====
    // This implements proper fluid dynamics for accurate vehicle control
    //
    // Control Matrix A (4×3): Maps control inputs [roll, pitch, yaw] to servo commands
    // Each column represents how a control input affects each servo
    // Each row represents one servo's contribution to forces/moments
    //
    // Physical model:
    // 1. Rudder deflection creates lift force perpendicular to flow
    // 2. Force magnitude: F = 0.5 * ρ * V² * A * Cl * δ
    // 3. Moments created by lever arms from CG to force application point
    // 4. Matrix accounts for geometric arrangement and flow conditions
    //
    // NOTE: This function calculates MAGNITUDES only. The sign convention
    // (which direction each servo rotates) is defined in _servo_sign_matrix
    // in the constructor. To reverse a servo, change its sign in the constructor.

    const float mass = VEHICLE_MASS;
    const float Ixx = VEHICLE_IXX;
    const float Iyy = VEHICLE_IYY;
    const float Izz = VEHICLE_IZZ;

    const float V = velocity;
    const float V_squared = V * V;
    const float q = DYNAMIC_PRESSURE_FACTOR * V_squared;

    float velocity_factor = (V > 0.1f) ? (V / (V + VELOCITY_SCALE_CONSTANT)) : MIN_VELOCITY_FACTOR;
    velocity_factor = constrain(velocity_factor, MIN_VELOCITY_FACTOR, 1.0f);

    const float A1 = (RUDDER_AREA_TOP_LEFT * 1e-4f) * RUDDER_CL * FINITE_SPAN_FACTOR;
    const float A2 = (RUDDER_AREA_TOP_RIGHT * 1e-4f) * RUDDER_CL * FINITE_SPAN_FACTOR;
    const float A3 = (RUDDER_AREA_BOTTOM_LEFT * 1e-4f) * RUDDER_CL * FINITE_SPAN_FACTOR;
    const float A4 = (RUDDER_AREA_BOTTOM_RIGHT * 1e-4f) * RUDDER_CL * FINITE_SPAN_FACTOR;

    const float wake1 = WAKE_REDUCTION_TOP;
    const float wake2 = WAKE_REDUCTION_TOP;
    const float wake3 = WAKE_REDUCTION_BOTTOM;
    const float wake4 = WAKE_REDUCTION_BOTTOM;

    const float ly = LEVER_ARM_YAW;
    const float lz = LEVER_ARM_PITCH;
    const float lx = LEVER_ARM_ROLL;

    const float F1_base = q * A1 * MAX_RUDDER_DEFLECTION * wake1 * velocity_factor;
    const float F2_base = q * A2 * MAX_RUDDER_DEFLECTION * wake2 * velocity_factor;
    const float F3_base = q * A3 * MAX_RUDDER_DEFLECTION * wake3 * velocity_factor;
    const float F4_base = q * A4 * MAX_RUDDER_DEFLECTION * wake4 * velocity_factor;

    Eigen::Matrix<float, 4, 3> magnitude_matrix;
    magnitude_matrix.setZero();

    float F_base[4] = {F1_base, F2_base, F3_base, F4_base};
    float moments[3] = {lx / Ixx, ly / Iyy, lz / Izz};
    for (int axis = 0; axis < 3; axis++)
    {
        for (int servo = 0; servo < 4; servo++)
        {
            magnitude_matrix(servo, axis) = (F_base[servo] / mass) + (F_base[servo] * moments[axis]);
        }
    }

    _control_matrix = magnitude_matrix.cwiseProduct(_servo_sign_matrix);

    for (int j = 0; j < 3; j++)
    {
        float col_norm = _control_matrix.col(j).norm();
        if (col_norm > 1e-6f)
        {
            _control_matrix.col(j) /= col_norm;
        }
    }

    _control_matrix = _control_matrix.cwiseMax(-10.0f).cwiseMin(10.0f);
}

bool Batman::ActuatorManager::_activatePID(PID &pid, bool &enabled_flag, double &output_ref, bool enable, const char *pid_name)
{
    if (enable == enabled_flag)
    {
        return enabled_flag;
    }

    enabled_flag = enable;
    if (enable)
    {
        pid.SetMode(AUTOMATIC);
        LOG_INFO_F(Module::ACTUATOR, "%s PID activated.", pid_name);
    }
    else
    {
        pid.SetMode(MANUAL);
        output_ref = 0.0;
        LOG_INFO_F(Module::ACTUATOR, "%s PID deactivated.", pid_name);
    }
    return enabled_flag;
}

bool Batman::ActuatorManager::_tryHandleSpecialSetpoint(float value, std::function<void(bool)> enableFunc, const char *name)
{
    if (fabsf(value + 1.0f) < 1e-6f)
    {
        enableFunc(true);
        LOG_INFO_F(Module::ACTUATOR, "%s PID enabled via setpoint packet", name);
        return true;
    }
    else if (fabsf(value + 2.0f) < 1e-6f)
    {
        enableFunc(false);
        LOG_INFO_F(Module::ACTUATOR, "%s PID disabled via setpoint packet", name);
        return true;
    }
    return false;
}

bool Batman::ActuatorManager::activateRollPID(bool enable)
{
    return _activatePID(_rollPID, _rollPIDEnabled, _rollOutput, enable, "Roll");
}

bool Batman::ActuatorManager::activatePitchPID(bool enable)
{
    return _activatePID(_pitchPID, _pitchPIDEnabled, _pitchOutput, enable, "Pitch");
}

bool Batman::ActuatorManager::activateDepthPID(bool enable)
{
    // Depth and Pitch are cascaded: when Depth PID is activated we need
    // the Pitch loop to be active so the depth-produced pitch command can
    // be tracked. Enabling depth therefore also enables pitch. Disabling
    // depth also disables pitch since they are coupled.
    const bool depth_result = _activatePID(_depthPID, _depthPIDEnabled, _depthOutput, enable, "Depth");
    if (enable)
    {
        // Ensure pitch loop is active for cascaded operation. Ignore the
        // return value here; the important part is the side-effect.
        activatePitchPID(true);
    }
    else
    {
        // When disabling depth, also disable pitch since they are cascaded
        activatePitchPID(false);
    }
    return depth_result;
}

bool Batman::ActuatorManager::activateYawPID(bool enable)
{
    return _activatePID(_yawPID, _yawPIDEnabled, _yawOutput, enable, "Yaw");
}
