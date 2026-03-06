# Yaw Control Implementation Summary

**Date:** November 5, 2025  
**Status:** ✅ **COMPLETE** - Firmware uploaded, ROS interface built, UI ready for testing

## Overview

This document summarizes the implementation of yaw PID control for the underwater vehicle. Yaw control enables autonomous heading maintenance and supports coordinated turns when combined with roll control.

## Implementation Details

### 1. Firmware Changes

#### Configuration (`code/firmware/include/batman/config.h`)
- Added yaw PID default gains:
  - `KP_YAW = 0.001`
  - `KI_YAW = 0.001`
  - `KD_YAW = 0.01`

#### Packet Definitions (`code/packet/include/batman/packet.h`)
- Added packet IDs:
  - `PID_ID_YAW = 0x04` (for PID gain updates)
  - `SETPOINT_ID_YAW = 0x13` (for yaw setpoint commands)
- Added button mask constants:
  - `BUTTON_YAW_ENABLE = (1u << 6)` (bit 6)
  - `BUTTON_YAW_DISABLE = (1u << 7)` (bit 7)

#### ActuatorManager (`code/firmware/include/batman/ActuatorManager.h` & `.cpp`)
- Added yaw PID member variables:
  - `_yawSetpoint`, `_yawInput`, `_yawOutput`
  - `_Kp_yaw`, `_Ki_yaw`, `_Kd_yaw`
  - `PID _yawPID` object
  - `_yawPIDEnabled` flag

- Added methods:
  - `setYawPIDGains(double kp, double ki, double kd)`
  - `setYawSetpoint(float yaw_deg)`
  - `getYawPIDGains()`, `getYawSetpoint()`
  - `activateYawPID(bool enable)`

- Updated `init()` method:
  - Configured yaw PID with AUTOMATIC mode and output limits [-1.0, 1.0]

- Updated `update()` method:
  - Added yaw PID computation using IMU yaw feedback
  - Integrated yaw command into control effectiveness matrix
  - Added joystick button handling for yaw PID enable/disable
  - Combined joystick yaw input with PID correction: `yaw_cmd = joystick.yaw + _yawOutput`

- Updated packet handlers:
  - `applyPIDPacket()` now handles `PID_ID_YAW`
  - `applySetpoint()` now handles `SETPOINT_ID_YAW`

### 2. ROS Interface Changes

#### BatmanInterface (`code/surface-computer/src/batman_interface`)
- Added subscriptions:
  - `/yaw_pid_values` (Float32MultiArray) - receives PID gains from tuning scripts
  - `/set_yaw` (Float32) - receives yaw setpoint commands

- Added callbacks:
  - `yawPIDCallback()` - forwards PID gains to firmware via UDP
  - `setYawCallback()` - forwards yaw setpoint to firmware via UDP

- Added state variables:
  - `yaw_p_`, `yaw_i_`, `yaw_d_` - stores latest yaw PID gains

### 3. System Identification Scripts

#### Yaw Controller SysID (`code/utils/controllers/sysid_yaw_controller.py`)
New Python script for yaw system identification experiments:
- **Purpose:** Characterize yaw dynamics via step response tests
- **Features:**
  - Automated step response experiments
  - Configurable step magnitude, duration, and count
  - Auto-enable/disable yaw PID controller
  - Real-time monitoring of yaw angle and yaw rate
  - DVL velocity tracking for sideslip detection
  - Supports custom PID gains via CLI

**Usage:**
```bash
# Basic experiment with default settings
python3 sysid_yaw_controller.py

# Custom experiment: 6 steps, ±45°, 20s each
python3 sysid_yaw_controller.py --steps 6 --magnitude 45 --duration 20

# With custom PID gains
python3 sysid_yaw_controller.py --pid 0.8 0.02 0.15

# Start from current heading
python3 sysid_yaw_controller.py --initial-yaw current
```

#### Coordinated Turn Test (`code/utils/controllers/coordinated_turn_test.py`)
New Python script for testing coordinated turns:
- **Purpose:** Test simultaneous yaw and roll control for efficient turns
- **Features:**
  - Commands both yaw (heading change) and roll (bank angle)
  - Configurable turn angle and bank angle
  - Alternating or unidirectional turns
  - Monitors coupling effects between yaw and roll
  - Custom PID gains for both axes

**Usage:**
```bash
# Single 90° turn with 15° bank
python3 coordinated_turn_test.py

# Four alternating 60° turns, 12° bank, 15s each
python3 coordinated_turn_test.py --turns 4 --turn-angle 60 --roll-angle 12 --duration 15 --alternate

# With custom PID tuning
python3 coordinated_turn_test.py --yaw-pid 0.8 0.02 0.15 --roll-pid 1.2 0.03 0.2
```

### 3. RViz UI Integration

#### Vehicle Information Widget Updates

Added yaw control UI to the rviz aerial plugins panel, following the same pattern as existing roll/pitch/depth controls:

**Features Added:**
- **Yaw PID Gain Inputs:** Text fields for P, I, D gains (default: 0.8, 0.02, 0.15)
- **Publish YAW PID Button:** Sends gain updates to firmware via `/yaw_pid_values` topic
- **Desired Yaw Input:** Text field for commanding heading in degrees
- **Set YAW Button:** Publishes desired heading via `/set_yaw` topic
- **Yaw Controller Status:** Visual indicator showing Active (green) / Inactive (red) state
- **File Persistence:** 
  - Saves PID gains to `values/pid_values_yaw_history.txt` and `values/pid_values_yaw_latest.txt`
  - Saves desired yaw to `values/desired_yaw_history.txt` and `values/desired_yaw_latest.txt`
  - Automatically loads latest values on startup

**Implementation Details:**
- Publishers: `yaw_pid_publisher_` (Float32MultiArray), `yaw_setpoint_publisher_` (Float32), `yaw_status_publisher_` (Bool)
- File format matches existing controllers (timestamped history + space-separated latest)
- Status updates via `/yaw_active` topic subscription
- UI layout integrated into main vehicle information panel

**Usage:**
1. Launch rviz with flight info panel
2. Enter desired PID gains in Yaw PID section
3. Click "Publish YAW PID" to update firmware
4. Enter desired heading angle (degrees)
5. Click "Set YAW" to command new heading
6. Monitor status indicator for controller state

## Testing Procedure

### Prerequisites
1. Build and flash updated firmware to Teensy
2. Build updated ROS workspace
3. Ensure vehicle is in water with IMU, DVL, and depth sensors operational

### Phase 1: Yaw System Identification

**Objective:** Characterize yaw dynamics and tune PID gains

1. **Start ROS bag recording:**
   ```bash
   cd ~/code_bases/projection-tuv/code/surface-computer
   ros2 bag record -a -o ~/bags/yaw_sysid_$(date +%Y%m%d_%H%M%S)
   ```

2. **Run baseline yaw sysid experiment:**
   ```bash
   cd ~/code_bases/projection-tuv/code/utils/controllers
   python3 sysid_yaw_controller.py --steps 4 --magnitude 30 --duration 15
   ```

3. **Observe the response:**
   - Monitor terminal output for yaw angle tracking
   - Check for steady-state error, overshoot, oscillations
   - Note maximum yaw rate achieved

4. **Analyze bag data** (after experiment):
   - Use existing analysis scripts to extract step response
   - Identify time constant, settling time, overshoot
   - Compare with roll dynamics

5. **Iterate PID tuning:**
   - If sluggish: increase P gain
   - If oscillatory: reduce P, increase D
   - If steady-state error: increase I (carefully)
   - Re-run experiment with adjusted gains:
     ```bash
     python3 sysid_yaw_controller.py --pid <P> <I> <D> --steps 4 --magnitude 30
     ```

### Phase 2: Coordinated Turn Testing

**Objective:** Verify yaw and roll can work together for coordinated maneuvers

1. **Start new ROS bag:**
   ```bash
   ros2 bag record -a -o ~/bags/coordinated_turn_$(date +%Y%m%d_%H%M%S)
   ```

2. **Run single coordinated turn test:**
   ```bash
   cd ~/code_bases/projection-tuv/code/utils/controllers
   python3 coordinated_turn_test.py --turns 1 --turn-angle 90 --roll-angle 15 --duration 20
   ```

3. **Observe coordinated behavior:**
   - Vehicle should bank (roll) into the turn
   - Yaw should change smoothly to new heading
   - Monitor pitch for unexpected coupling
   - Check DVL for lateral velocity (sideslip)

4. **Test alternating turns:**
   ```bash
   python3 coordinated_turn_test.py --turns 4 --turn-angle 60 --roll-angle 12 --alternate
   ```

5. **Evaluate turn quality:**
   - Minimal sideslip (low lateral DVL velocity)
   - Smooth heading transitions
   - Stable depth and pitch during turns
   - Consistent turn radius

### Phase 3: Integration Testing

1. **Test manual override:**
   - With yaw PID enabled, manually command yaw via joystick
   - Verify joystick takes precedence (feedforward + PID correction)

2. **Test autonomous waypoint navigation** (future):
   - Command sequence of yaw setpoints
   - Vehicle should track headings autonomously
   - Combine with depth/pitch control for 3D navigation

3. **Test emergency scenarios:**
   - Disable yaw PID mid-turn
   - Verify vehicle responds to manual commands
   - Re-enable and confirm controller resumes

## Expected Behavior

### Yaw Control Characteristics
- **Response type:** First-order or underdamped second-order
- **Time constant:** Likely 3-8 seconds (slower than roll)
- **Steady-state gain:** Should approach 1.0 (command = response)
- **Coupling:** Minimal effect on roll/pitch if properly tuned

### Coordinated Turn Characteristics
- **Bank angle:** 10-20° typical for moderate turns
- **Turn coordination:** Yaw rate proportional to bank angle
- **Efficiency:** Reduced sideslip compared to flat (zero-roll) turns
- **Control authority:** Sufficient rudder effectiveness at operating speed

## Troubleshooting

### Yaw Not Responding
- Check IMU yaw data is being published (`/imu` topic)
- Verify yaw PID is enabled (button bit 6 or setpoint packet)
- Confirm control effectiveness matrix includes yaw column
- Check servo sign convention for yaw axis

### Oscillations in Yaw
- Reduce P gain
- Increase D gain
- Check for noise in yaw measurement (filter IMU if needed)
- Verify servo response is not delayed

### Poor Turn Coordination
- Adjust relative timing of roll and yaw commands
- Tune bank angle for given turn radius
- Check for excessive sideslip via DVL lateral velocity
- Ensure roll and yaw PIDs are not fighting each other

### Heading Drift
- Increase I gain (but watch for integrator windup)
- Check for IMU bias in yaw measurement
- Verify vehicle is trimmed (no inherent yaw moment)

## Next Steps

1. ✅ **Build and deploy:** ~~Compile firmware and ROS packages, flash to vehicle~~
   - Firmware built and uploaded successfully (confirmed via terminal monitor)
   - ROS workspace built successfully (rviz_aerial_plugins compiled)
2. **Run experiments:** Follow testing procedure above
3. **Tune PIDs:** Iterate gains based on observed response
4. **Document results:** Record PID values and response characteristics
5. **Update AGILITY_AND_CONTROL_ROADMAP.md:** Mark yaw control complete

## Related Files

**Firmware:**
- `code/firmware/include/batman/config.h`
- `code/firmware/include/batman/ActuatorManager.h`
- `code/firmware/src/ActuatorManager.cpp`
- `code/packet/include/batman/packet.h`

**ROS Interface:**
- `code/surface-computer/src/batman_interface/include/batman_interface/batman_interface_component.hpp`
- `code/surface-computer/src/batman_interface/src/batman_interface_component.cpp`

**Controllers/Scripts:**
- `code/utils/controllers/sysid_yaw_controller.py`
- `code/utils/controllers/coordinated_turn_test.py`

**RViz UI:**
- `code/surface-computer/src/rviz_aerial_plugins/include/rviz_aerial_plugins/displays/flight_info/vehicle_information_widget.hpp`
- `code/surface-computer/src/rviz_aerial_plugins/src/rviz_aerial_plugins/displays/flight_info/vehicle_information_widget.cpp`

**Documentation:**
- `.github/copilot-instructions.md` (updated with yaw observations)
- `docs/AGILITY_AND_CONTROL_ROADMAP.md` (tracking yaw control milestone)
