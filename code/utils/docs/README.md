# System Identification Tools for Towed Underwater Vehicle

This directory contains Python scripts for analyzing ROS2 bag data from your towed underwater vehicle (TUV) experiments to perform system identification and extract control parameters.

## Scripts Overview

### 🆕 AUTOMATED SYSTEM ID EXPERIMENTS

#### 1. `sysid_depth_controller.py` - Automated Depth Experiments
**Purpose**: Run controlled depth step response experiments automatically.

**Usage**:
```bash
# Auto-start bag recording and run depth experiment
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30

# Or run experiment directly (manual bag recording)
./sysid_depth_controller.py --steps 3 --magnitude 1.0 --duration 30
```

#### 2. `sysid_pitch_controller.py` - Automated Pitch Experiments
**Purpose**: Run controlled pitch step response experiments automatically.

**Usage**:
```bash
# Auto-start bag recording and run pitch experiment
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20

# Or run experiment directly
./sysid_pitch_controller.py --steps 4 --magnitude 10 --duration 20
```

#### 3. `sysid_roll_controller.py` - Automated Roll Experiments
**Purpose**: Run controlled roll step response experiments automatically.

**Usage**:
```bash
# Auto-start bag recording and run roll experiment
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15

# Or run experiment directly
./sysid_roll_controller.py --steps 4 --magnitude 15 --duration 15
```

#### 4. `sysid_full_controller.py` ⭐ **NEW - Full System Controller Test**
**Purpose**: Activate ALL PID controllers simultaneously (depth, pitch, roll) with custom gains and track performance in real-time.

**Usage**:
```bash
# Basic test with single depth setpoint
./run_sysid_experiment.sh full --depth 3.0

# Multiple depth setpoints with custom PID gains
./run_sysid_experiment.sh full --depth 2.0 3.0 4.0 \
    --depth-pid 0.5 0.05 0.1 \
    --pitch-pid 0.8 0.02 0.15 \
    --roll-pid 1.2 0.03 0.2 \
    --duration 30

# Test depth hold with climbing attitude
./run_sysid_experiment.sh full --depth 3.0 --pitch 10.0 --duration 60

# Run interactive examples
./FULL_CONTROLLER_EXAMPLES.sh
```

**Features**:
- ✅ All three controllers active simultaneously
- ✅ Custom PID gains for each controller
- ✅ Single or multiple depth setpoints
- ✅ Real-time monitoring with error tracking
- ✅ Comprehensive statistics (average errors)
- ✅ Tests coupled dynamics (pitch affects depth, etc.)
- ✅ Automatic safety features and graceful shutdown

**See**: `FULL_CONTROLLER_GUIDE.md` for complete documentation and `SYSID_EXPERIMENTS_README.md` for single-axis tests

---

### DATA ANALYSIS SCRIPTS

### 5. `analyze_pitch_dynamics.py` ⭐ **NEW - Pitch Time Constant Analysis**
**Purpose**: Extract the time constant (τ) for pitch control, treating the system as a first-order lag compensator.

**What it does**:
- Extracts pitch angle (from IMU quaternion) and joystick input from ROS2 bags
- **NEW**: Uses angular velocity (pitch rate) directly from IMU for validation
- **NEW**: Includes depth data to confirm climbing/descending dynamics
- Detects step inputs (maximum joystick deflection periods)
- Fits first-order exponential response: `θ(t) = θ₀ + K(1 - e^(-(t-t₀)/τ))`
- Calculates time constant τ, steady-state gain K, and settling time
- Generates detailed plots showing pitch, pitch rate, depth, and joystick

**Usage** (run inside Pixi-managed environment):
```bash
# From repository root
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000

# Specify output directory
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --output ./results

# Adjust detection parameters
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --min-duration 5.0 --threshold 0.9
```

**Outputs**:
- `pitch_overview.png` - Full experiment timeline with pitch, pitch rate, depth, joystick, and PID flags
- `step_response_N_direction.png` - Individual fitted step responses with rate and depth
# System Identification Tools — quick index

This folder contains the system-identification scripts, analyses and short references used for ROV PID and LQR experiments. Detailed guides live in the files linked below; this `README.md` is a short index so you can find the authoritative documentation quickly.

Canonical docs
- `SYSID_EXPERIMENTS_README.md` — Full experiments guide for depth/pitch/roll and wrappers (canonical experiments doc).
- `FULL_CONTROLLER_GUIDE.md` — Full-system controller guide (detailed usage & safety for the "full" experiment).
- `PITCH_ANALYSIS_README.md` — Theory and usage for pitch time-constant analysis (analysis of `analyze_pitch_dynamics.py`).
- `LQR_SYSID_README.md` — Canonical LQR system-identification & MATLAB workflow.
- `CHANGELOG_ROADMAP.md` — Changelog and short roadmap (burst-publish reliability fix and next steps).
- `WORKFLOW_DIAGRAM.md` — ASCII workflow diagram for LQR pipeline.

Quick references
- `SYSID_SUMMARY.md` — One-page quick reference for running experiments and common topics (quick start card).
- `LQR_QUICK_REF.md` — One-page cheat sheet for LQR workflow.

Notes
- If you are looking for scripts, see `../controllers/` and `../analysis/` relative to this folder.
- If you edit a canonical doc, please update this index if the top-level structure changes.

Last updated: 2025-11-06
cd code/surface-computer
