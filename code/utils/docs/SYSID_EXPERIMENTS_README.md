# System Identification Experiment Scripts

## Overview

This directory contains **automated experiment scripts** for performing system identification on your underwater ROV's control systems. Each script independently tests one controller (depth, pitch, or roll) by sending step inputs and recording the system response.

## 🚀 Quick Start

### 1. Depth Controller System ID
```bash
# Terminal 1: Start ROS bag recording
ros2 bag record -a -o ~/ROSBAGS/depth_sysid_$(date +%Y%m%d_%H%M%S)

# Terminal 2: Run depth experiment (3 steps, ±1m, 30s each)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_depth_controller.py --steps 3 --magnitude 1.0 --duration 30
```

### 2. Pitch Controller System ID
```bash
# Terminal 1: Start ROS bag recording
ros2 bag record -a -o ~/ROSBAGS/pitch_sysid_$(date +%Y%m%d_%H%M%S)

# Terminal 2: Run pitch experiment (4 steps, ±10°, 20s each)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_pitch_controller.py --steps 4 --magnitude 10 --duration 20
```

### 3. Roll Controller System ID
```bash
# Terminal 1: Start ROS bag recording
ros2 bag record -a -o ~/ROSBAGS/roll_sysid_$(date +%Y%m%d_%H%M%S)

# Terminal 2: Run roll experiment (4 steps, ±15°, 15s each)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_roll_controller.py --steps 4 --magnitude 15 --duration 15
```

---

## 📋 Experiment Scripts

### `sysid_lqr_data_collection.py` - LQR System ID (Underwater Dynamics)

**Purpose**: Collect open-loop excitation data for LQR controller design, capturing true underwater vehicle dynamics at stable depth.

**What it measures**:
- Full 5-state system dynamics: sway, heave, roll, pitch, yaw
- Cross-coupling effects between all controllable degrees of freedom
- Response to chirp, multisine, PRBS, or step excitation signals
- Surge velocity as exogenous input (measured from towing boat)

**Key Features**:
- **Underwater Testing**: Automatically dives to target depth (>0m) for realistic dynamics
- **Stability Phase**: Waits for depth and towing speed stabilization before excitation
- **Open-Loop Operation**: Disables all PIDs during data collection
- **Rich Excitation**: Multiple signal types for comprehensive frequency coverage

**System model** (5 controllable states):
```
x = [sway_vel, heave_vel, roll, pitch, yaw]ᵀ  (controllable)
u = [roll_cmd, pitch_cmd, yaw_cmd]ᵀ          (actuator commands)
w = [surge_vel]                             (exogenous towing speed)

ẋ = A x + B u + B_w w
y = C x + D u + D_w w
```

**Usage**:
```bash
# Underwater LQR data collection (recommended)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py \
  --experiment chirp \
  --duration 120 \
  --freq-range 0.1 5.0 \
  --amplitude 50 \
  --dive-depth 2.0 \
  --nominal-speed 1.5

# Surface testing (not recommended - different dynamics)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py \
  --experiment multisine \
  --duration 60 \
  --dive-depth 0 \
  --nominal-speed 1.5

# Custom underwater experiment
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py \
  --experiment prbs \
  --actuators 0 1 2 \
  --dive-depth 3.0 \
  --dive-timeout 90 \
  --stability-timeout 45 \
  --nominal-speed 2.0
```

**Parameters**:
- `--experiment` - Signal type: `chirp`, `multisine`, `prbs`, `step` (required)
- `--duration T` - Experiment duration in seconds (default: 120)
- `--freq-range F_MIN F_MAX` - Frequency range in Hz (default: 0.1 5.0)
- `--amplitude A` - Excitation amplitude (default: 50)
- `--actuators` - Which actuators to excite: 0=roll, 1=pitch, 2=yaw, 3=spare (default: all)
- `--dive-depth D` - Target depth in meters (default: 2.0, set to 0 for surface)
- `--dive-timeout T` - Max time to wait for dive completion (default: 60s)
- `--stability-timeout T` - Time to wait for stability at depth (default: 30s)
- `--nominal-speed S` - Expected towing boat speed in m/s (default: 1.5)
- `--sample-rate R` - Data sampling rate in Hz (default: 200)

**What happens** (Underwater Mode: `--dive-depth > 0`):
1. **Dive Phase**: Enables depth PID, dives to target depth, waits for completion
2. **Stability Phase**: Monitors depth and towing speed until both are stable
3. **Recording Phase**: Starts ROS bag recording to capture complete system state
4. **Open-Loop Phase**: Disables ALL PIDs for true open-loop identification
5. **Excitation Phase**: Sends excitation signals to specified actuators
6. **Data Collection**: Records 6-state vector + 4 actuator commands at high rate

**What happens** (Surface Mode: `--dive-depth = 0`):
1. **Recording Phase**: Starts ROS bag recording immediately
2. **Open-Loop Phase**: Disables ALL PIDs immediately
3. **Excitation Phase**: Sends excitation signals (surface dynamics only)

**Topics published**:
- `/joy` (sensor_msgs/Joy) - Actuator commands (roll/pitch/yaw)
- `/joy/buttons_mask` (UInt8) - PID enable/disable control
- `/set_depth` (Float32) - Depth setpoint during dive phase

**Topics monitored** (all recorded in ROS bag):
- `/imu` (sensor_msgs/Imu) - Attitude (roll, pitch, yaw) and rates
- `/dvl_velocity` (geometry_msgs/Twist) - Body-frame velocities (surge, sway, heave)
- `/depth` (Float32) - Depth measurement
- All control topics and internal PID states

**⚠️ CRITICAL SAFETY NOTES**:
- **Open-Loop Operation**: ALL PIDs are disabled during excitation - vehicle has no automatic stability
- **Underwater Depth**: Test depth must provide adequate clearance from bottom
- **Towing Speed**: Surface boat must maintain CONSTANT speed throughout experiment
- **Actuator Limits**: Excitation amplitude should not saturate servos (start small)
- **Emergency Override**: Have joystick ready to manually stabilize if needed
- **Coordinate with Boat**: Surface boat operator must maintain steady course and speed

**Data Quality Checks**:
- **Towing Speed Consistency**: Coefficient of variation < 10% (ideally < 5%)
- **Depth Stability**: < 5cm variation during excitation
- **Sensor Data**: No dropouts or noise spikes
- **Actuator Response**: Commands within expected ranges

---

### `sysid_depth_controller.py` - Depth System ID

**Purpose**: Characterize depth control dynamics (vertical position control)

**What it measures**:
- Time constant τ for depth response
- Steady-state gain K (meters/command)
- Rise time and settling time
- Overshoot and damping characteristics

**System model**:
```
First-order:  z(s) / z_cmd(s) = K / (τs + 1)
Second-order: z(s) / z_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
```

**Usage**:
```bash
# Basic usage (3 steps, ±1m, 30s)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_depth_controller.py

# Custom experiment
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_depth_controller.py \
  --steps 5 \
  --magnitude 2.0 \
  --duration 45 \
  --initial-depth 3.0 \
  --verbose

# Manual PID control (you enable/disable via joystick)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_depth_controller.py --manual-pid
```

**Parameters**:
- `--steps N` - Number of step responses (default: 3)
- `--duration T` - Duration per step in seconds (default: 30)
- `--magnitude M` - Step size in meters (default: 1.0)
- `--initial-depth D` - Starting depth in meters (default: 2.0)
- `--manual-pid` - Don't auto-enable depth PID controller
- `--verbose` - Print status every second

**What happens**:
1. Waits for all sensors to be active
2. Optionally sets default PID gains (P=0.5, I=0.05, D=0.1)
3. Enables depth controller (button bit 3) AND roll controller (button bit 0) for stability
4. Moves to initial depth and stabilizes
5. Alternates between depth_up and depth_down steps
6. Returns to initial depth
7. Disables depth controller (keeps roll PID enabled for safety)

**Topics published**:
- `/set_depth` (Float32) - Depth setpoint in meters
- `/depth_pid_values` (Float32MultiArray) - PID gains [P, I, D]
- `/joy/buttons_mask` (UInt8) - Button bits to enable/disable controller

**Topics monitored**:
- `/depth` (atl_msgs/Depth) - Current depth and temperature
- `/imu` (sensor_msgs/Imu) - Attitude (pitch, roll)
- `/dvl_velocity` (geometry_msgs/Twist) - DVL velocity

---

### `sysid_pitch_controller.py` - Pitch System ID

**Purpose**: Characterize pitch control dynamics (nose up/down angle control)

**What it measures**:
- Time constant τ for pitch response
- Steady-state gain K (degrees/command)
- Maximum pitch rate (degrees/second)
- Coupling with depth (climb/descend during pitch)

**System model**:
```
First-order:  θ(s) / θ_cmd(s) = K / (τs + 1)
Second-order: θ(s) / θ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
```

**Usage**:
```bash
# Basic usage (4 steps, ±10°, 20s)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_pitch_controller.py

# Larger pitch angles
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_pitch_controller.py \
  --steps 6 \
  --magnitude 15 \
  --duration 25 \
  --verbose

# Manual PID control
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_pitch_controller.py --manual-pid
```

**Parameters**:
- `--steps N` - Number of step responses (default: 4)
- `--duration T` - Duration per step in seconds (default: 20)
- `--magnitude M` - Step size in degrees (default: 10.0)
- `--initial-pitch P` - Starting pitch in degrees (default: 0.0)
- `--manual-pid` - Don't auto-enable pitch PID controller
- `--verbose` - Print status every second

**What happens**:
1. Waits for all sensors (including pitch rate from IMU)
2. Optionally sets default PID gains (P=0.8, I=0.02, D=0.15)
3. Enables pitch controller (button bit 6) AND roll controller (button bit 0) for stability
4. Moves to initial pitch (typically 0°) and stabilizes
5. Alternates between pitch_up and pitch_down steps
6. Tracks maximum pitch rate during each step
7. Returns to level (0°)
8. Disables pitch controller (keeps roll PID enabled for safety)

**Topics published**:
- `/set_pitch` (Float32) - Pitch setpoint in degrees
- `/pitch_pid_values` (Float32MultiArray) - PID gains [P, I, D]
- `/joy/buttons_mask` (UInt8) - Button bits to enable/disable controller

**Topics monitored**:
- `/imu` (sensor_msgs/Imu) - Pitch angle, pitch rate, roll
- `/depth` (atl_msgs/Depth) - Monitor depth changes during pitch
- `/desired_pitch` (Float32) - PID controller output
- `/dvl_velocity` (geometry_msgs/Twist) - Vertical velocity

**⚠️ SAFETY**: Large pitch angles cause the vehicle to climb or descend! Monitor depth closely or enable depth hold controller simultaneously.

---

### `sysid_roll_controller.py` - Roll System ID

**Purpose**: Characterize roll control dynamics (bank angle control)

**What it measures**:
- Time constant τ for roll response
- Steady-state gain K (degrees/command)
- Maximum roll rate (degrees/second)
- Roll dynamics are typically faster than pitch

**System model**:
```
First-order:  φ(s) / φ_cmd(s) = K / (τs + 1)
Second-order: φ(s) / φ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
```

**Usage**:
```bash
# Basic usage (4 steps, ±15°, 15s)
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_roll_controller.py

# Larger roll angles
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_roll_controller.py \
  --steps 6 \
  --magnitude 20 \
  --duration 20 \
  --verbose

# Manual PID control
cd code/surface-computer
pixi run python3 ../utils/controllers/sysid_roll_controller.py --manual-pid
```

**Parameters**:
- `--steps N` - Number of step responses (default: 4)
- `--duration T` - Duration per step in seconds (default: 15)
- `--magnitude M` - Step size in degrees (default: 15.0)
- `--initial-roll R` - Starting roll in degrees (default: 0.0)
- `--manual-pid` - Don't auto-enable roll PID controller
- `--verbose` - Print status every second

**What happens**:
1. Waits for all sensors (including roll rate from IMU)
2. Optionally sets default PID gains (P=1.2, I=0.03, D=0.2)
3. Enables roll controller (button bit 0)
4. Moves to level (0°) and stabilizes
5. Alternates between roll_left and roll_right steps
6. Tracks maximum roll rate during each step
7. Returns to level (0°)
8. Disables roll controller

**Topics published**:
- `/set_roll_angle` (Float32) - Roll setpoint in degrees
- `/roll_pid_values` (Float32MultiArray) - PID gains [P, I, D]
- `/joy/buttons_mask` (UInt8) - Button bits to enable/disable controller

**Topics monitored**:
- `/imu` (sensor_msgs/Imu) - Roll angle, roll rate, pitch
- `/depth` (atl_msgs/Depth) - Monitor depth (should be constant)
- `/dvl_velocity` (geometry_msgs/Twist) - Lateral velocity

---

## 🔧 Communication Protocol

All scripts use the ROS2 ↔ Teensy communication protocol defined in:
```
/home/risc/git-lab/projection-tuv/code/packet/include/batman/packet.h
```

### Button Mask Definitions
Controllers are enabled/disabled using button bits:

| Controller | Enable Bit | Disable Bit | Topics |
|------------|-----------|-------------|---------|
| Roll       | Bit 0 (0x01) | Bit 1 (0x02) | `/set_roll_angle`, `/roll_pid_values` |
| Depth      | Bit 3 (0x08) | Bit 4 (0x10) | `/set_depth`, `/depth_pid_values` |
| Pitch      | Bit 6 (0x40) | Bit 7 (0x80) | `/set_pitch`, `/pitch_pid_values` |
| Yaw        | Bit 15 (0x8000) | Bit 11 (0x0800) | `/set_yaw`, `/yaw_pid_values` |

### Setpoint Packets
Simple setpoint format: `[id (1 byte)][value (4 bytes float)]`

| Setpoint | ID | Topic | Units |
|----------|-----|-------|-------|
| Depth    | 0x10 | `/set_depth` | meters |
| Pitch    | 0x11 | `/set_pitch` | degrees |
| Roll     | 0x12 | `/set_roll_angle` | degrees |

### PID Tuning Packets
PID format: `[id (1 byte)][P (4 bytes)][I (4 bytes)][D (4 bytes)]`

| Controller | ID | Topic | Notes |
|------------|-----|-------|-------|
| Roll       | 0x01 | `/roll_pid_values` | Fast dynamics |
| Depth      | 0x02 | `/depth_pid_values` | Slow dynamics |
| Pitch      | 0x03 | `/pitch_pid_values` | Medium dynamics |

---

## 📊 Post-Experiment Analysis

After recording ROS bags, analyze the data using existing scripts:

### For Pitch Analysis
```bash
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/pitch_sysid_20241104_153000

# Quick pitch vs joystick plot
pixi run python3 ../utils/plot_pitch_vs_joystick.py ~/ROSBAGS/pitch_sysid_20241104_153000
```

### For Multi-Axis Analysis
```bash
cd code/surface-computer
pixi run python3 ../utils/extract_and_align_data.py ~/ROSBAGS/roll_sysid_20241104_160000

# Run system identification (damping + authority)
cd ~/ROSBAGS/roll_sysid_20241104_160000
pixi run python3 ../../code/utils/run_system_identification.py
```

### Expected Outputs
- **Time constants** (τ): How fast the system responds
  - Depth: typically 2-10 seconds
  - Pitch: typically 1-5 seconds
  - Roll: typically 0.5-3 seconds

- **Gains** (K): Steady-state response per unit command
  - Depth: meters per command
  - Pitch/Roll: degrees per command

- **Rise time**: Time to reach 90% of final value (≈2.2τ)
- **Settling time**: Time to stay within 5% of final value (≈3τ)
- **Overshoot**: Peak value beyond setpoint (indicates damping)

---

## 🛠️ Customization

### Modify PID Gains
Edit the `set_XXX_pid_gains()` calls in each script:

```python
# Depth controller (slow, integrative system)
self.set_depth_pid_gains(p=0.5, i=0.05, d=0.1)

# Pitch controller (medium speed, coupled to depth)
self.set_pitch_pid_gains(p=0.8, i=0.02, d=0.15)

# Roll controller (fast, direct control)
self.set_roll_pid_gains(p=1.2, i=0.03, d=0.2)
```

### Change Step Patterns
Modify the `run_experiment()` method to create custom step patterns:

```python
# Example: Doublet input (up-down-up)
targets = [initial + magnitude, initial - magnitude, initial + magnitude]
for target in targets:
    self.set_pitch_setpoint(target)
    time.sleep(duration)
```

### Multi-Axis Experiments
To test controller coupling, enable multiple controllers:

```python
# Enable both depth and pitch
self.enable_depth_controller()
self.enable_pitch_controller()

# Send commands to both
self.set_depth_setpoint(3.0)
self.set_pitch_setpoint(10.0)
```

---

## ⚠️ Safety Considerations

1. **Monitor depth during pitch experiments** - Large pitch angles cause climbing/diving
2. **Start with small magnitudes** - Test ±5° pitch or ±0.5m depth first
3. **Check battery voltage** - Low voltage affects actuator performance
4. **Verify sensor data** - Wait for all sensors before starting experiment
5. **Have manual override ready** - Use joystick to take control if needed
6. **Record everything** - Always start ROS bag recording first
7. **Post-flight review** - Check for oscillations, saturation, or instability

## 🛡️ PID Stability During Experiments

**Important**: For vehicle stability, the scripts now maintain different PID states during experiments:

| Experiment | Controller Disabled | Controller Enabled | Stability |
|------------|-------------------|-------------------|-----------|
| **Depth** | Depth PID | Roll PID | ✅ Vehicle stays upright |
| **Pitch** | Pitch PID | Roll PID | ✅ Vehicle stays upright |
| **Yaw** | Yaw PID | Roll PID | ✅ Vehicle stays upright |
| **Roll** | Roll PID | None | ⚠️ Vehicle may become unstable |

**Why this matters**:
- **Depth/Pitch/Yaw experiments**: The controller being tested is disabled, but roll PID remains active to keep the vehicle level and stable during maneuvers
- **Roll experiments**: Roll PID is disabled (this is what we're testing), so the vehicle may drift or become unstable - monitor closely
- **Safety**: Emergency shutdown keeps roll PID enabled for safe recovery

---

## 🐛 Troubleshooting

### "Timeout waiting for sensors"
- Check that ROS nodes are running: `ros2 topic list`
- Verify Teensy is connected: `ros2 topic echo /imu`
- Check network connection to Teensy

### "Controller not responding"
- Verify button mask is being published: `ros2 topic echo /joy/buttons_mask`
- Check Teensy firmware logs for PID enable messages
- Try manual enable via joystick first

### "Large oscillations or instability"
- PID gains may be too high (reduce P and D)
- Increase derivative filter time constant
- Check for sensor noise or lag
- Reduce step magnitude

### "Poor tracking (large steady-state error)"
- Increase integral gain (I)
- Check for actuator saturation
- Verify setpoint is within vehicle limits

---

## 📚 Theory References

### First-Order System
```
G(s) = K / (τs + 1)

Time constant τ: Time to reach 63.2% of final value
Gain K: Steady-state output per unit input
Rise time: ~2.2τ
Settling time (2%): ~4τ
```

### Second-Order System
```
G(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)

Natural frequency ωₙ: Oscillation frequency without damping
Damping ratio ζ: Amount of damping (0=undamped, 1=critically damped)
Overshoot: exp(-ζπ/√(1-ζ²)) for ζ < 1
```

### PID Tuning Rules (Ziegler-Nichols)
```
P controller:   Kp = 0.5 * Ku
PI controller:  Kp = 0.45 * Ku,  Ki = 1.2 * Kp / Pu
PID controller: Kp = 0.6 * Ku,   Ki = 2 * Kp / Pu,  Kd = Kp * Pu / 8

Where:
  Ku = Ultimate gain (gain at stability limit)
  Pu = Ultimate period (oscillation period at Ku)
```

---

## 📁 Related Files

- **Analysis scripts**: `analyze_pitch_dynamics.py`, `run_system_identification.py`
- **Data extraction**: `extract_and_align_data.py`
- **Visualization**: `plot_pitch_vs_joystick.py`, `plot_pitch_steps.py`
- **Documentation**: `README.md`, `PITCH_ANALYSIS_README.md`
- **Firmware**: `/home/risc/git-lab/projection-tuv/code/firmware/src/ActuatorManager.cpp`
- **ROS interface**: `/home/risc/rov/src/teensy_interface/`

---

**Last Updated**: November 9, 2025
**Author**: ROV System Identification Tools
