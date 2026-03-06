# Full System PID Controller Experiment Guide

## Overview

The `sysid_full_controller.py` script enables comprehensive multi-axis controller testing by activating **all PID controllers simultaneously** (depth, pitch, and roll). This allows you to:

- Test coupled dynamics between all three control axes
- Validate PID tuning across the entire system
- Observe real-world interactions (e.g., pitch affecting depth rate)
- Track system performance in real-time with comprehensive monitoring

## Quick Start

### Basic Usage

```bash
# Single depth setpoint with default PID gains
./run_sysid_experiment.sh full --depth 3.0

# Multiple depth setpoints
./run_sysid_experiment.sh full --depth 2.0 3.0 4.0 --duration 30
```

### Custom PID Gains

```bash
# Specify custom PID gains for all three controllers
./run_sysid_experiment.sh full --depth 2.5 \
    --depth-pid 0.6 0.06 0.12 \
    --pitch-pid 0.9 0.03 0.18 \
    --roll-pid 1.3 0.04 0.25 \
    --duration 40
```

### Advanced Testing

```bash
# Test depth hold with climbing attitude (nose up)
./run_sysid_experiment.sh full --depth 3.0 --pitch 10.0 --duration 60

# Test depth hold with non-zero roll
./run_sysid_experiment.sh full --depth 2.5 --roll 5.0 --duration 45

# Verbose monitoring with multiple setpoints
./run_sysid_experiment.sh full --depth 2.0 2.5 3.0 3.5 --verbose
```

## Command-Line Arguments

### Required Arguments

| Argument | Type | Description |
|----------|------|-------------|
| `--depth` | float(s) | Depth setpoint(s) in meters. Can specify multiple values for sequential testing. |

### Optional Arguments

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| `--duration` | float | 30.0 | Duration at each depth setpoint (seconds) |
| `--pitch` | float | 0.0 | Target pitch angle (degrees) |
| `--roll` | float | 0.0 | Target roll angle (degrees) |
| `--depth-pid` | P I D | 0.5 0.05 0.1 | Depth controller PID gains |
| `--pitch-pid` | P I D | 0.8 0.02 0.15 | Pitch controller PID gains |
| `--roll-pid` | P I D | 1.2 0.03 0.2 | Roll controller PID gains |
| `--verbose` | flag | false | Print detailed status including DVL and yaw |

## What the Script Does

### Initialization Phase

1. **Validates all arguments** and checks for safety limits
2. **Waits for sensor data** from depth sensor, IMU, and DVL
3. **Configures PID gains** for all three controllers
4. **Enables all controllers** simultaneously (depth, pitch, roll)

### Execution Phase

For each depth setpoint:
1. **Commands all setpoints** (depth, pitch, roll)
2. **Monitors in real-time** for specified duration
3. **Tracks errors** and accumulates statistics
4. **Displays status** including:
   - Current depth with error
   - Current pitch/roll with rates and errors
   - DVL velocities (if verbose)
   - Yaw angle and rate (if verbose)

### Completion Phase

1. **Prints statistics** (average errors across all samples)
2. **Returns to safe state** (first depth setpoint, level attitude)
3. **Disables all controllers** gracefully
4. **Saves ROS bag** with all recorded data

## Real-Time Monitoring Output

```
[18.5s / 30.0s]
  Depth:   2.98m (err: -0.020m) | Pitch:   0.2° (+0.1°/s, err:  +0.2°) | Roll:  -0.1° (-0.2°/s, err:  -0.1°)
```

### Status Fields

- **Depth**: Current depth in meters
  - `err`: Error from target (negative = too shallow, positive = too deep)
- **Pitch**: Current pitch angle in degrees
  - Rate in parentheses (°/s)
  - `err`: Error from target pitch
- **Roll**: Current roll angle in degrees
  - Rate in parentheses (°/s)
  - `err`: Error from target roll

### Verbose Output (--verbose flag)

```
  DVL: vx=+0.05, vy=-0.02, vz=-0.12 m/s | Yaw:  85.3° (+2.1°/s)
```

## Example Workflows

### 1. Basic PID Validation

Test default gains at a single depth:

```bash
./run_sysid_experiment.sh full --depth 3.0 --duration 60
```

**Goal**: Verify all controllers are stable and tracking setpoints accurately.

### 2. PID Tuning Test

Test new PID gains you want to validate:

```bash
./run_sysid_experiment.sh full --depth 2.5 \
    --depth-pid 0.7 0.07 0.14 \
    --pitch-pid 1.0 0.04 0.20 \
    --roll-pid 1.5 0.05 0.30 \
    --duration 45
```

**Goal**: Observe controller response and check for oscillations, overshoot, or steady-state error.

### 3. Multi-Depth Step Response

Test system response to depth changes:

```bash
./run_sysid_experiment.sh full --depth 2.0 3.0 4.0 2.5 --duration 30
```

**Goal**: Characterize settling time, overshoot, and cross-coupling between axes during transitions.

### 4. Coupled Dynamics Test

Test depth control while maintaining a climbing/diving attitude:

```bash
# Nose up (should want to rise, depth controller fights this)
./run_sysid_experiment.sh full --depth 3.0 --pitch 15.0 --duration 60

# Nose down (should want to sink, depth controller fights this)
./run_sysid_experiment.sh full --depth 3.0 --pitch -10.0 --duration 60
```

**Goal**: Understand how pitch affects depth control and tune accordingly.

### 5. Complete System Characterization

Full test with verbose monitoring:

```bash
./run_sysid_experiment.sh full \
    --depth 2.0 2.5 3.0 3.5 4.0 \
    --depth-pid 0.6 0.06 0.12 \
    --pitch-pid 0.9 0.03 0.18 \
    --roll-pid 1.3 0.04 0.25 \
    --duration 40 \
    --verbose
```

**Goal**: Complete dataset for system identification and controller optimization.

## Safety Features

### Automatic Safety Checks

- **Depth validation**: Rejects negative depth values
- **Pitch limits**: Warns if pitch > ±30° (may cause rapid depth changes)
- **Roll limits**: Warns if roll > ±45° (potentially unsafe)
- **Interrupt handling**: Ctrl+C safely disables all controllers

### Emergency Stop

Press **Ctrl+C** at any time to:
1. Immediately interrupt the experiment
2. Command safe setpoints (2m depth, level attitude)
3. Disable all PID controllers
4. Shut down gracefully

Post-Experiment Analysis

The experiment automatically records a ROS bag (via `run_sysid_experiment.sh`). Run analysis inside the Pixi-managed `surface-computer` environment so dependencies and ROS bindings are consistent:

```bash
# From the repository root - run analysis inside the surface-computer Pixi environment
cd code/surface-computer
# Extract and align data (runs the script inside Pixi)
pixi run python3 ../utils/extract_and_align_data.py ~/ROSBAGS/full_sysid_YYYYMMDD_HHMMSS

# Analyze dynamics
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/full_sysid_YYYYMMDD_HHMMSS

# Plot results
pixi run python3 ../utils/plot_pitch_steps.py ~/ROSBAGS/full_sysid_YYYYMMDD_HHMMSS
```

## Experiment Statistics

At the end of each run, the script prints accumulated statistics:

```
📊 EXPERIMENT STATISTICS:
  Average depth error: 0.0234 m
  Average pitch error: 0.421°
  Average roll error:  0.185°
  Total samples: 180
```

Use these metrics to:
- **Compare** different PID tuning attempts
- **Quantify** controller performance
- **Optimize** gains for minimal steady-state error

## Tips and Best Practices

### 1. Start Conservative

- Begin with **shorter durations** (20-30s) to verify stability
- Use **single depth setpoints** before multiple transitions
- Test with **default gains** before custom tuning

### 2. Gradual Progression

```bash
# Phase 1: Verify system works
./run_sysid_experiment.sh full --depth 2.5 --duration 30

# Phase 2: Test depth transitions
./run_sysid_experiment.sh full --depth 2.0 3.0 --duration 30

# Phase 3: Test with custom gains
./run_sysid_experiment.sh full --depth 2.5 --depth-pid 0.6 0.06 0.12 --duration 40
```

### 3. Monitor DVL Data

Use `--verbose` to see velocity data - helps identify:
- **Unexpected motion** (vehicle drifting)
- **Thruster saturation** (high speeds with poor tracking)
- **Cross-coupling** (lateral motion during depth/pitch changes)

### 4. Document Your Tests

Keep a log of experiments:

```bash
# Good practice: use descriptive bag names
./run_sysid_experiment.sh full --depth 3.0 \
    --depth-pid 0.7 0.07 0.14 \
    --bag-name full_tuning_attempt_3
```

### 5. Safety First

- **Never test** with untested gains on expensive hardware
- **Always monitor** the vehicle during experiments
- **Be ready** to hit Ctrl+C if behavior is unstable
- **Start shallow** (< 3m) for initial tests

## Troubleshooting

### Controllers Not Activating

**Symptom**: Vehicle doesn't respond to setpoints

**Checks**:
1. Verify topics are active: `ros2 topic list`
2. Check teensy interface is running
3. Ensure button mask publishing is working

### Excessive Oscillation

**Symptom**: Vehicle oscillates around setpoint

**Solution**: Reduce P gain or increase D gain
```bash
# Example: Reduce pitch P gain from 0.8 to 0.6
./run_sysid_experiment.sh full --depth 3.0 --pitch-pid 0.6 0.02 0.15
```

### Slow Response

**Symptom**: Vehicle takes too long to reach setpoint

**Solution**: Increase P gain (carefully!)
```bash
# Example: Increase depth P gain from 0.5 to 0.7
./run_sysid_experiment.sh full --depth 3.0 --depth-pid 0.7 0.05 0.1
```

### Steady-State Error

**Symptom**: Vehicle settles near but not at setpoint

**Solution**: Increase I gain slightly
```bash
# Example: Increase depth I gain from 0.05 to 0.08
./run_sysid_experiment.sh full --depth 3.0 --depth-pid 0.5 0.08 0.1
```

Integration with Existing Tools

This script is designed to work seamlessly with your existing analysis pipeline. Prefer running analysis inside the Pixi-managed `surface-computer` environment:

```bash
# Run experiment (same as before)
./run_sysid_experiment.sh full --depth 2.0 3.0 --duration 30

# The bag is automatically saved to ~/ROSBAGS/full_sysid_TIMESTAMP

# Analyze using Pixi to ensure correct environment and ROS bindings
cd code/surface-computer
pixi run python3 ../utils/extract_and_align_data.py ~/ROSBAGS/full_sysid_*
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/full_sysid_*
```

## Comparison with Single-Axis Tests

| Feature | Single-Axis (depth/pitch/roll) | Full System (full) |
|---------|-------------------------------|-------------------|
| Controllers active | 1 | 3 (all) |
| Complexity | Low | High |
| Realism | Limited | High (real operation) |
| Isolation | Good | Poor (coupled) |
| Use case | Initial tuning | Final validation |

**Recommendation**: Use single-axis scripts for initial PID tuning, then validate with full-system tests.

## Support

For questions or issues:
1. Check `./run_sysid_experiment.sh --help`
2. Check `./sysid_full_controller.py --help`
3. Review experiment output and statistics
4. Examine ROS bag data for anomalies
