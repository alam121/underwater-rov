# System ID Experiments - Quick Reference Card

## 🎯 Three Independent Scripts for Testing Each Controller

### 1️⃣ DEPTH CONTROLLER
```bash
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30
```
- Tests: Vertical position control (depth hold)
- Sends: Depth setpoint commands (meters)
- Enables: Depth PID via button bit 3, Roll PID via button bit 0 (for stability)
- Topics: `/set_depth`, `/depth_pid_values`

### 2️⃣ PITCH CONTROLLER
```bash
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20
```
- Tests: Nose up/down angle control
- Sends: Pitch setpoint commands (degrees)
- Enables: Pitch PID via button bit 6, Roll PID via button bit 0 (for stability)
- Topics: `/set_pitch`, `/pitch_pid_values`
- ⚠️ Warning: Large pitch angles cause depth changes!

### 3️⃣ ROLL CONTROLLER
```bash
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15
```
- Tests: Bank left/right angle control
- Sends: Roll setpoint commands (degrees)
- Enables: Roll PID via button bit 0
- Topics: `/set_roll_angle`, `/roll_pid_values`

---

## 📋 What Each Script Does

**All scripts automatically**:
1. Wait for sensors to be active
2. Set initial PID gains (customizable)
3. Enable the controller being tested AND roll PID (for stability, except roll experiments)
4. Move to initial setpoint and stabilize
5. Execute alternating step responses (up/down or left/right)
6. Monitor and log real-time status
7. Return to initial position
8. Disable the tested controller (keeps roll PID enabled for safety)
9. Shut down gracefully

**What YOU need to do**:
1. Source ROS workspace: `source ~/rov/install/setup.bash`
2. Run the script (it handles bag recording if using `run_sysid_experiment.sh`)
3. Monitor the output - verify the vehicle responds to commands
4. After completion, analyze with Pixi-managed commands (recommended):

```bash
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py <bagdir_or_file>
pixi run python3 ../utils/extract_and_align_data.py <bagdir_or_file>
```

---

## 🔧 Communication Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    ROS2 System (Host PC)                        │
│                                                                 │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  sysid_XXX_controller.py (Python Script)                 │  │
│  │  - Publishes: setpoints, PID gains, button masks        │  │
│  │  - Subscribes: IMU, depth, DVL for monitoring           │  │
│  └────────────────┬─────────────────────────────────────────┘  │
│                   │                                             │
│  ┌────────────────▼─────────────────────────────────────────┐  │
│  │  teensy_interface_node (C++)                             │  │
│  │  - Forwards setpoints → UDP packets → Teensy            │  │
│  │  - Forwards button mask → UDP packets → Teensy          │  │
│  │  - Receives telemetry from Teensy → ROS topics          │  │
│  └────────────────┬─────────────────────────────────────────┘  │
│                   │ UDP over Ethernet                           │
└───────────────────┼─────────────────────────────────────────────┘
                    │
                    │ 192.168.1.177:8888 (send to Teensy)
                    │ 192.168.1.177:8889 (receive from Teensy)
                    │
┌───────────────────▼─────────────────────────────────────────────┐
│                    Teensy 4.1 (Embedded)                        │
│                                                                 │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  NetworkManager (C++)                                    │  │
│  │  - Receives UDP packets (setpoints, PID, button masks)  │  │
│  │  - Parses packets and calls ActuatorManager             │  │
│  │  - Sends telemetry back to ROS                          │  │
│  └────────────────┬─────────────────────────────────────────┘  │
│                   │                                             │
│  ┌────────────────▼─────────────────────────────────────────┐  │
│  │  ActuatorManager (C++)                                   │  │
│  │  - Applies PID gains via applyPIDPacket()               │  │
│  │  - Applies setpoints via applySetpoint()                │  │
│  │  - Enables/disables controllers via button mask         │  │
│  │  - Runs PID loops: depth, pitch, roll                   │  │
│  │  - Computes control matrix and servo commands           │  │
│  └────────────────┬─────────────────────────────────────────┘  │
│                   │                                             │
│  ┌────────────────▼─────────────────────────────────────────┐  │
│  │  Servo/Thruster Outputs                                  │  │
│  │  - PWM signals to ESCs and servos                       │  │
│  └──────────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────┘
```

---

## 📊 What You're Measuring

### Time Constant (τ)
- How fast the system responds to commands
- Units: seconds
- Measured: Time to reach 63.2% of final value

### Steady-State Gain (K)
- Output per unit input at equilibrium
- Units: meters/cmd (depth) or degrees/cmd (pitch/roll)
- Measured: Final value ÷ step magnitude

### Rise Time
- Time to reach 90% of final value
- Approximately: 2.2 × τ

### Settling Time
- Time to stay within ±2% of final value
- Approximately: 4 × τ

### Overshoot
- Peak value beyond setpoint (if any)
- Indicates damping ratio (ζ)

---

## 🔑 Key Topics and Messages

| Purpose | Topic | Message Type | Published By |
|---------|-------|--------------|--------------|
| Depth setpoint | `/set_depth` | `std_msgs/Float32` | sysid script |
| Pitch setpoint | `/set_pitch` | `std_msgs/Float32` | sysid script |
| Roll setpoint | `/set_roll_angle` | `std_msgs/Float32` | sysid script |
| Depth PID gains | `/depth_pid_values` | `std_msgs/Float32MultiArray` | sysid script |
| Pitch PID gains | `/pitch_pid_values` | `std_msgs/Float32MultiArray` | sysid script |
| Roll PID gains | `/roll_pid_values` | `std_msgs/Float32MultiArray` | sysid script |
| Button mask | `/joy/buttons_mask` | `std_msgs/UInt8` | sysid script |
| IMU data | `/imu` | `sensor_msgs/Imu` | teensy_interface |
| Depth data | `/depth` | `atl_msgs/Depth` | teensy_interface |
| DVL velocity | `/dvl_velocity` | `geometry_msgs/Twist` | teensy_interface |
| Desired pitch | `/desired_pitch` | `std_msgs/Float32` | teensy_interface |

---

## 🛡️ PID Stability During Experiments

**Critical Safety Feature**: For vehicle stability, experiments now maintain different PID states:

| Experiment Type | PID Disabled | PID Enabled | Vehicle Stability |
|----------------|-------------|-------------|-------------------|
| **Depth Test** | Depth PID | Roll PID | ✅ Stays upright |
| **Pitch Test** | Pitch PID | Roll PID | ✅ Stays upright |
| **Yaw Test** | Yaw PID | Roll PID | ✅ Stays upright |
| **Roll Test** | Roll PID | None | ⚠️ May become unstable |

**Why this matters**:
- **Depth/Pitch/Yaw experiments**: Only the controller being tested is disabled, roll PID keeps vehicle level
- **Roll experiments**: Roll PID is disabled (being tested), monitor vehicle closely
- **Emergency safety**: Ctrl+C keeps roll PID enabled for safe recovery

✅ **Automatic sensor validation** - Waits for all sensors before starting
✅ **Graceful Ctrl+C handling** - Disables controllers and returns to safe state
✅ **Real-time monitoring** - Prints depth, attitude, velocity every few seconds
✅ **PID enable/disable** - Explicit controller activation via button masks
✅ **Roll PID stability** - Keeps roll PID enabled during depth/pitch/yaw experiments
✅ **Magnitude validation** - Warns if step size is too large
✅ **Manual override option** - Use `--manual-pid` to control via joystick

---

## 📁 Files Created

- **`sysid_depth_controller.py`** - Depth experiment script (270 lines)
- **`sysid_pitch_controller.py`** - Pitch experiment script (305 lines)
- **`sysid_roll_controller.py`** - Roll experiment script (301 lines)
- **`run_sysid_experiment.sh`** - Wrapper with auto bag recording (165 lines)
- **`SYSID_EXPERIMENTS_README.md`** - Complete documentation (650 lines)
- **`SYSID_QUICK_START.sh`** - Quick reference guide (82 lines)

All scripts are executable and ready to use!

---
**Last Updated**: November 9, 2025
**Location**: `code/utils` (scripts live under `code/utils` and `code/utils/controllers`)

## LQR System Identification — short summary

Below is a concise summary of the LQR system-identification workflow (moved here from `SUMMARY.md` to reduce duplication). For the full LQR documentation see `LQR_SYSID_README.md` and `LQR_QUICK_REF.md`.

### What it provides
- A reproducible pipeline to collect open-loop data (chirp/multisine/step/PRBS), extract continuous-time state-space models (A, B), and design LQR gains (K) in MATLAB.

### Quick workflow
1. Collect data on the ROV (open-loop, PIDs disabled):
    ```bash
    ./run_lqr_experiment.sh chirp
    ```
2. Extract model in MATLAB:
    ```matlab
    [sys_c, sys_d, A, B, C, D] = extract_lqr_model('sysid_data/sysid_lqr_chirp_TIMESTAMP.mat');
    ```
3. Design LQR in MATLAB:
    ```matlab
    [K, sys_cl, metrics] = design_lqr_controller('rov_lqr_model.mat', 'balanced');
    ```

### Safety note (critical)
- LQR experiments are open-loop: all PIDs are disabled. Ensure manual override, clear area, and someone monitoring the vehicle.

For the full detailed LQR package (MATLAB scripts, presets, examples and implementation snippets) see `LQR_SYSID_README.md`.

---

**Last Updated**: November 4, 2024
**Location**: `code/utils` (scripts live under `code/utils` and `code/utils/controllers`)
