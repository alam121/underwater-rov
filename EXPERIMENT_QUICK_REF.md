# 🚀 Towed Underwater Vehicle - Experiment Quick Reference

## Prerequisites

### Environment Setup
Your `.bashrc` automatically sources the ROS2 Humble environment and the surface-computer workspace when you open a terminal. The Pixi environment is also auto-activated when you're in the project directory.

### Hardware Requirements
- ✅ Teensy firmware flashed and running
- ✅ ROS2 nodes active (`batman_interface`, sensors)
- ✅ Vehicle in water with adequate clearance
- ✅ Surface boat ready for towing
- ✅ Manual override joystick available

---

## 🎯 PID Tuning Experiments

### Depth PID Tuning
```bash
# Basic depth step response (recommended first)
cd code/utils/scripts
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30 --initial-depth 2.0

# With custom PID gains
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30 --pid 0.5 0.05 0.1

# Larger depth range testing
./run_sysid_experiment.sh depth --steps 5 --magnitude 2.0 --duration 45 --initial-depth 3.0 --pid 0.7 0.08 0.12

# Manual PID control (you enable/disable via joystick)
./run_sysid_experiment.sh depth --manual-pid

# Quick depth test (5 steps, ±0.5m, 20s each)
./run_sysid_experiment.sh depth --steps 5 --magnitude 0.5 --duration 20 --pid 0.4 0.03 0.08
```

### Pitch PID Tuning
```bash
# Basic pitch step response (recommended first)
cd code/utils/scripts
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20

# With custom PID gains
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20 --pid 0.8 0.02 0.15

# Larger pitch angles
./run_sysid_experiment.sh pitch --steps 6 --magnitude 15 --duration 25 --pid 1.0 0.03 0.2

# Manual PID control
./run_sysid_experiment.sh pitch --manual-pid

# Quick pitch test (3 steps, ±5°, 15s each)
./run_sysid_experiment.sh pitch --steps 3 --magnitude 5 --duration 15 --pid 0.6 0.01 0.1
```

### Roll PID Tuning
```bash
# Basic roll step response (recommended first)
cd code/utils/scripts
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15

# With custom PID gains
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15 --pid 1.2 0.03 0.2

# Larger roll angles
./run_sysid_experiment.sh roll --steps 6 --magnitude 20 --duration 20 --pid 1.5 0.04 0.25

# Manual PID control
./run_sysid_experiment.sh roll --manual-pid

# Quick roll test (3 steps, ±10°, 12s each)
./run_sysid_experiment.sh roll --steps 3 --magnitude 10 --duration 12 --pid 1.0 0.02 0.15
```

### Yaw PID Tuning
```bash
# Basic yaw step response (recommended first)
cd code/utils/scripts
./run_sysid_experiment.sh yaw --steps 4 --magnitude 15 --duration 20

# With custom PID gains
./run_sysid_experiment.sh yaw --steps 4 --magnitude 15 --duration 20 --pid 0.8 0.02 0.15

# Larger yaw angles
./run_sysid_experiment.sh yaw --steps 6 --magnitude 25 --duration 30 --pid 1.0 0.03 0.2

# Manual PID control
./run_sysid_experiment.sh yaw --manual-pid

# Quick yaw test (3 steps, ±10°, 15s each)
./run_sysid_experiment.sh yaw --steps 3 --magnitude 10 --duration 15 --pid 0.6 0.01 0.1
```

---

## 🔬 LQR System Identification

### Underwater LQR Data Collection (RECOMMENDED)
```bash
# Standard underwater experiment (dives to 2m depth)
cd code/utils/scripts
./run_lqr_experiment.sh chirp --amplitude 50 --duration 120 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5

# Shorter underwater test
./run_lqr_experiment.sh multisine --amplitude 30 --duration 60 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5

# Deep underwater test
./run_lqr_experiment.sh prbs --amplitude 40 --duration 90 --freq-min 0.1 --freq-max 3.0 --nominal-speed 2.0
```

### Surface LQR Data Collection (for comparison)
```bash
# Surface testing (no diving phase)
cd code/utils/scripts
./run_lqr_experiment.sh chirp --amplitude 30 --duration 60 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5

# Surface multisine
./run_lqr_experiment.sh multisine --amplitude 25 --duration 45 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5
```

### Selective Actuator Testing
```bash
# Test only roll and pitch actuators
cd code/utils/scripts
./run_lqr_experiment.sh chirp --actuators 0 1 --amplitude 50 --duration 90 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5

# Test only yaw actuator
./run_lqr_experiment.sh step --actuators 2 --amplitude 40 --duration 60 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5
```

---

## 📊 Data Analysis

### Post-Experiment Analysis
```bash
# Analyze pitch controller performance (bags are automatically named descriptively)
cd code/surface-computer
python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/pitch_sysid_*

# Quick pitch vs joystick plot
python3 ../utils/plot_pitch_vs_joystick.py ~/ROSBAGS/pitch_sysid_*

# Multi-axis analysis (use the descriptive bag directory name)
python3 ../utils/extract_and_align_data.py ~/ROSBAGS/roll_sysid_*
cd ~/ROSBAGS/roll_sysid_*
python3 ../../code/utils/run_system_identification.py
```

### MATLAB Analysis (LQR Models)
```bash
# In MATLAB, load and analyze LQR data (files saved to ~/ROSBAGS/lqr_sysid/ with descriptive names)
>> data = load('~/ROSBAGS/lqr_sysid/lqr_sysid_chirp_*/sysid_lqr_chirp_*.mat');
>> controllable_states = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]
>> surge_vel = data.states(:, 6);              % Towing speed
>> exp_data = iddata(controllable_states, data.inputs(:,1:3), 1/data.sampling_rate);
>> sys = ssest(exp_data, 5);  % Estimate 5-state model
>> [A, B, C, D] = ssdata(sys);
```

---

## 🛠️ PID Gain Tuning Workflow

### Step 1: Individual Controller Tuning
1. **Start with Roll PID** (fastest dynamics, least coupling)
2. **Tune Pitch PID** (medium dynamics, affects depth)
3. **Tune Depth PID** (slowest dynamics, cascaded with pitch)
4. **Tune Yaw PID** (directional control)

### Step 2: Gain Adjustment Guidelines
```python
# Conservative starting gains (command line arguments)
roll_pid = {'P': 1.2, 'I': 0.03, 'D': 0.2}   # Fast response
pitch_pid = {'P': 0.8, 'I': 0.02, 'D': 0.15} # Medium response
depth_pid = {'P': 0.5, 'I': 0.05, 'D': 0.1}  # Slow response
yaw_pid = {'P': 0.8, 'I': 0.02, 'D': 0.15}   # Medium response
```

**Command Line Usage:**
```bash
# Add --pid P I D to any experiment command
cd code/utils/scripts
./run_sysid_experiment.sh depth --pid 0.5 0.05 0.1
./run_sysid_experiment.sh pitch --pid 0.8 0.02 0.15
```

### Step 3: Ziegler-Nichols Tuning Method
1. Set I=0, D=0, increase P until oscillation
2. Note ultimate gain Ku and period Pu
3. Calculate tuned gains:
   - P = 0.6 * Ku
   - I = 2 * P / Pu
   - D = P * Pu / 8

### Step 4: Validation
- Run step response tests
- Check for overshoot (<20%)
- Verify settling time (<2x desired)
- Ensure no oscillations

---

## ⚠️ Safety Checklist

### Pre-Experiment
- [ ] Vehicle in water with 2m+ clearance from bottom
- [ ] Surface boat operator briefed and ready
- [ ] Manual joystick override tested
- [ ] Battery voltage > 14V
- [ ] All sensors publishing (`ros2 topic list`)
- [ ] Emergency stop procedure clear

### During Experiment
- [ ] Monitor vehicle depth and attitude
- [ ] Watch towing speed consistency
- [ ] Have abort plan ready
- [ ] Keep clear of obstacles
- [ ] Coordinate with surface boat

### Emergency Procedures
```bash
# Emergency stop (from another terminal)
ros2 topic pub /joy/buttons_mask std_msgs/UInt8 "data: 255"  # Disable all PIDs
ros2 topic pub /joy sensor_msgs/Joy "{axes: [0,0,0,0], buttons: [0,0,0,0,0,0,0,0]}"
```

---

## 📁 File Locations

### Scripts
- `code/utils/controllers/sysid_depth_controller.py`
- `code/utils/controllers/sysid_pitch_controller.py`
- `code/utils/controllers/sysid_roll_controller.py`
- `code/utils/controllers/sysid_yaw_controller.py`
- `code/utils/controllers/sysid_lqr_data_collection.py`

### Documentation
- `code/utils/docs/SYSID_EXPERIMENTS_README.md` (detailed guide)
- `code/utils/docs/CHANGELOG_ROADMAP.md` (recent changes)

### Data Output
- ROS bags: `~/ROSBAGS/` (descriptive names with experiment parameters)
- LQR MATLAB files: `~/ROSBAGS/lqr_sysid/` (organized by experiment with options.json)
- Analysis scripts: `code/utils/analysis/`

---

## 🎯 Quick Start Commands

### For Complete PID Tuning Session
```bash
# Run all PID tuning experiments with conservative gains (bag recording automatic)
cd code/utils/scripts
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15 --pid 1.2 0.03 0.2
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20 --pid 0.8 0.02 0.15
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30 --pid 0.5 0.05 0.1
./run_sysid_experiment.sh yaw --steps 4 --magnitude 15 --duration 20 --pid 0.8 0.02 0.15
```

### For LQR Model Development
```bash
# Underwater LQR data collection (bag recording automatic)
cd code/utils/scripts
./run_lqr_experiment.sh chirp --amplitude 50 --duration 120 --freq-min 0.1 --freq-max 5.0 --nominal-speed 1.5
```

---

**Last Updated**: November 9, 2025  
**Focus**: PID tuning and LQR system identification for towed underwater vehicle  
**Note**: All commands now use automated shell scripts that handle ROS bag recording</content>
<parameter name="filePath">/home/risc/code_bases/projection-tuv/EXPERIMENT_QUICK_REF.md