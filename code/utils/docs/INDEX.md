# System Identification Scripts - INDEX

**Location**: `code/utils` (scripts live under `code/utils` and `code/utils/controllers`)

## 🎯 NEW: Automated System ID Experiment Scripts

### Core Experiment Scripts (Python)
| Script | Purpose | Lines | Usage |
|--------|---------|-------|-------|
| **sysid_depth_controller.py** | Automated depth controller testing | 270 | `./sysid_depth_controller.py --steps 3` |
| **sysid_pitch_controller.py** | Automated pitch controller testing | 305 | `./sysid_pitch_controller.py --steps 4` |
| **sysid_roll_controller.py** | Automated roll controller testing | 301 | `./sysid_roll_controller.py --steps 4` |

### Helper Scripts (Bash)
| Script | Purpose | Lines | Usage |
|--------|---------|-------|-------|
| **run_sysid_experiment.sh** | Wrapper with auto bag recording | 165 | `./run_sysid_experiment.sh depth --steps 3` |
| **SYSID_QUICK_START.sh** | Display quick reference guide | 82 | `./SYSID_QUICK_START.sh` |
| **COMPLETE_WORKFLOW_EXAMPLE.sh** | Step-by-step tutorial | 290 | `./COMPLETE_WORKFLOW_EXAMPLE.sh` |

### Documentation (Markdown)
| File | Purpose | Lines | View |
|------|---------|-------|------|
| **SYSID_EXPERIMENTS_README.md** | Complete experiment guide | 650 | `cat SYSID_EXPERIMENTS_README.md` |
| **SYSID_SUMMARY.md** | Quick reference card | 280 | `cat SYSID_SUMMARY.md` |
| **INDEX.md** | This file | 120 | `cat INDEX.md` |

---

## 📋 What Each Script Does

### Experiment Scripts (Python)

**sysid_depth_controller.py**
- Tests depth hold controller (vertical position)
- Sends depth setpoints in meters
- Enables depth PID via button bit 2 (0x04)
- Alternates between deeper/shallower depths
- Monitors: depth, temperature, pitch, roll, DVL

**sysid_pitch_controller.py**
- Tests pitch angle controller (nose up/down)
- Sends pitch setpoints in degrees
- Enables pitch PID via button bit 4 (0x10)
- Alternates between pitch up/down
- Monitors: pitch angle, pitch rate, depth changes, DVL vertical velocity
- ⚠️ WARNING: Large pitch causes depth changes!

**sysid_roll_controller.py**
- Tests roll angle controller (bank left/right)
- Sends roll setpoints in degrees
- Enables roll PID via button bit 0 (0x01)
- Alternates between roll left/right
- Monitors: roll angle, roll rate, pitch coupling, DVL lateral velocity

### Wrapper Script (Bash)

**run_sysid_experiment.sh**
- Automatically starts ROS bag recording
- Runs the specified experiment (depth/pitch/roll)
- Monitors for Ctrl+C and cleans up gracefully
- Stops bag recording after experiment
- Prints location of saved bag file

Example:
```bash
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20
```

### Reference Scripts (Bash)

**SYSID_QUICK_START.sh**
- Displays quick reference guide
- Shows example commands for each experiment
- Lists common options and parameters
- Provides pre-flight checklist

**COMPLETE_WORKFLOW_EXAMPLE.sh**
- Step-by-step tutorial with all commands
- Shows preparation, execution, analysis
- Includes PID tuning guidelines
- Demonstrates iteration process

---

## 🚀 Quick Start (Copy-Paste Ready)

```bash
# 1. Source ROS workspace
source ~/rov/install/setup.bash

# 2. Go to system_id directory
cd /home/risc/code_bases/system_id

# 3. Run an experiment (choose one):

# DEPTH: 3 steps, ±1.0m, 30s each
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30

# PITCH: 4 steps, ±10°, 20s each
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20

# ROLL: 4 steps, ±15°, 15s each
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15

# 4. Analyze results (run inside Pixi-managed environment)
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/pitch_sysid_YYYYMMDD_HHMMSS
```

---

## 📊 Analysis Tools (Existing)

These scripts analyze the ROS bag data recorded during experiments:

| Script | Purpose | Usage |
|--------|---------|-------|
| **analyze_pitch_dynamics.py** | Extract pitch time constant | `cd code/surface-computer && pixi run python3 ../utils/analyze_pitch_dynamics.py <bagfile>` |
| **extract_and_align_data.py** | Extract all sensor data | `cd code/surface-computer && pixi run python3 ../utils/extract_and_align_data.py <bagfile>` |
| **run_system_identification.py** | Multi-axis system ID | `cd code/surface-computer && pixi run python3 ../utils/run_system_identification.py` |
| **plot_pitch_vs_joystick.py** | Quick pitch visualization | `cd code/surface-computer && pixi run python3 ../utils/plot_pitch_vs_joystick.py <bagfile>` |
| **inspect_bag_topics.py** | View bag contents | `cd code/surface-computer && pixi run python3 ../utils/inspect_bag_topics.py <bagfile>` |

---

## 🔧 Communication Flow

```
Python Script (sysid_XXX_controller.py)
    ↓ publishes
ROS Topics (/set_depth, /depth_pid_values, /joy/buttons_mask)
    ↓ subscribed by
teensy_interface_node (C++)
    ↓ forwards via
UDP Packets (192.168.1.177:8888)
    ↓ received by
Teensy NetworkManager
    ↓ parsed and applied by
ActuatorManager (PID controllers)
    ↓ outputs
Servo/Thruster Commands (PWM)
```

---

## 📖 Documentation Hierarchy

1. **START HERE**: `SYSID_SUMMARY.md` - Quick reference card
2. **TUTORIAL**: `COMPLETE_WORKFLOW_EXAMPLE.sh` - Step-by-step guide
3. **REFERENCE**: `SYSID_EXPERIMENTS_README.md` - Complete documentation
4. **THEORY**: `PITCH_ANALYSIS_README.md` - Analysis theory
5. **OVERVIEW**: `README.md` - All system ID tools

---

## ⚙️ Configuration

### Default PID Gains (in scripts)

**Depth Controller** (slow, integrative):
- P = 0.5, I = 0.05, D = 0.1

**Pitch Controller** (medium speed):
- P = 0.8, I = 0.02, D = 0.15

**Roll Controller** (fast dynamics):
- P = 1.2, I = 0.03, D = 0.2

To customize: Edit the `set_XXX_pid_gains()` call in each script.

### Default Step Parameters

| Controller | Steps | Magnitude | Duration |
|------------|-------|-----------|----------|
| Depth      | 3     | ±1.0 m    | 30 s     |
| Pitch      | 4     | ±10.0°    | 20 s     |
| Roll       | 4     | ±15.0°    | 15 s     |

Override with command-line arguments:
```bash
--steps N --magnitude M --duration T
```

---

## 🛡️ Safety Notes

✅ All scripts validate sensor availability before starting
✅ Graceful Ctrl+C handling (disables controllers, returns to safe state)
✅ Real-time monitoring of depth, attitude, velocity
✅ Manual override option (`--manual-pid`)
✅ Magnitude validation (warns if too large)

⚠️ **Pitch experiments**: Large pitch angles cause depth changes
⚠️ **Monitor battery**: Low voltage affects performance
⚠️ **Start conservative**: Use small magnitudes first

---

## 🐛 Common Issues

**"Timeout waiting for sensors"**
- Run: `ros2 topic list` and verify /imu, /depth are present
- Check Teensy network connection

**"Controller not responding"**
- Verify button mask: `ros2 topic echo /joy/buttons_mask`
- Check Teensy logs for PID enable messages

**"Poor fit (R² < 0.70)"**
- System may be nonlinear or higher order
- Try longer step durations
- Check for disturbances (currents, waves)

---

## 📁 File Listing

```
system_id/
├── sysid_depth_controller.py      ← Depth experiment script
├── sysid_pitch_controller.py      ← Pitch experiment script
├── sysid_roll_controller.py       ← Roll experiment script
├── run_sysid_experiment.sh        ← Wrapper with auto bag recording
├── SYSID_QUICK_START.sh           ← Quick reference guide
├── COMPLETE_WORKFLOW_EXAMPLE.sh   ← Step-by-step tutorial
├── SYSID_EXPERIMENTS_README.md    ← Complete documentation
├── SYSID_SUMMARY.md               ← Quick reference card
├── INDEX.md                       ← This file
├── analyze_pitch_dynamics.py      ← Pitch analysis (existing)
├── extract_and_align_data.py      ← Data extraction (existing)
├── run_system_identification.py   ← Multi-axis sysid (existing)
├── plot_pitch_vs_joystick.py      ← Visualization (existing)
├── inspect_bag_topics.py          ← Bag inspector (existing)
├── README.md                      ← Main documentation (updated)
└── PITCH_ANALYSIS_README.md       ← Pitch theory (existing)
```

---

**Created**: November 4, 2024
**Location**: `/home/risc/code_bases/system_id/`
**Total New Files**: 6 Python + 3 Bash + 3 Markdown = **12 files**
**Total Lines Added**: ~2,300 lines
