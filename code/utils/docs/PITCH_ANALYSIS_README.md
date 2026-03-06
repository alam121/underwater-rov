# Pitch Dynamics Analysis Tool

## Overview
This script analyzes pitch control dynamics from your towed underwater vehicle experiments to extract the **time constant (τ)** for pitch control, treating the system as a first-order lag compensator.

## Theory
The pitch dynamics are modeled as a first-order system:
```
θ(s) / u(s) = K / (τs + 1)
```

Where:
- **θ** = pitch angle (degrees)
- **u** = joystick pitch command (normalized -1 to +1)
- **K** = steady-state gain (deg/command)
- **τ** = time constant (seconds) - **this is what we're finding!**

The time constant τ represents how quickly the vehicle responds to pitch commands:
- **63.2%** of the final value is reached at time **τ**
- **95%** of the final value is reached at time **3τ** (settling time)

## What the Script Does

1. **Extracts data** from ROS2 bag:
   - Pitch angle from `/imu` topic (quaternion → Euler conversion)
   - Joystick pitch input from `/joy` topic (axes[1])
   - Roll PID and Depth PID active flags (if available)

2. **Detects step inputs**: Finds periods where you held the joystick at maximum throttle (≥80% deflection) for at least 2 seconds

3. **Fits first-order model**: For each step input, fits the exponential response curve:
   ```
   θ(t) = θ₀ + K(1 - e^(-(t-t₀)/τ))
   ```

4. **Calculates statistics**: Provides mean, std dev, min, and max for:
   - Time constant τ
   - Steady-state gain K
   - R² goodness of fit

5. **Generates plots**:
   - Overview of entire experiment (pitch angle, joystick, PID flags)
   - Individual step responses with fitted curves
   - Summary statistics file

## Usage

### Basic Usage
```bash
# Run the analysis inside the Pixi-managed surface-computer environment
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000
```

### Specify Output Directory
```bash
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --output ./pitch_results
```

### Adjust Detection Parameters
```bash
# Require longer step durations (5 seconds minimum)
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --min-duration 5.0

# Use stricter threshold (90% joystick deflection)
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --threshold 0.9
```

### Full Help
```bash
cd code/surface-computer
pixi run python3 ../utils/analyze_pitch_dynamics.py --help
```

## Output Files

The script generates the following in the output directory:

1. **`aligned_pitch_data.csv`** - Time-aligned data for further analysis
2. **`pitch_overview.png`** - Full experiment overview showing:
   - Pitch angle over time
   - Joystick input over time
   - Roll PID active periods
   - Depth PID active periods
3. **`step_response_N_direction.png`** - Individual step response plots with fitted curves
4. **`time_constant_summary.txt`** - Text summary of all results

## Interpreting Results

### Time Constant (τ)
- **Smaller τ** (< 1s) = Fast, responsive system
- **Larger τ** (> 3s) = Slow, sluggish system
- Typical underwater vehicles: **1-5 seconds**

### Steady-State Gain (K)
- Shows how many degrees of pitch you get per unit of joystick command
- Example: K = 20 deg/cmd means full joystick (+1.0) gives 20° pitch change

### R² (Goodness of Fit)
- **R² > 0.90** = Excellent fit, system behaves like first-order lag
- **R² < 0.70** = Poor fit, system may have more complex dynamics

### Using Results for Control Design

Once you have the time constant, you can:

1. **Tune PID controller**: Set derivative time ≈ τ, integral time ≈ 4τ
2. **Design feedforward**: Compensate for the lag using `1/(τs + 1)`
3. **Set realistic expectations**: Don't expect response faster than 3τ
4. **Model-based control**: Use τ and K for state-space or MPC design

## Data Requirements

For accurate results, your ROS2 bag should contain:

### Required Topics
- `/imu` (sensor_msgs/Imu) - Pitch angle from quaternion
- `/joy` (sensor_msgs/Joy) - Joystick commands

### Optional Topics (helpful for context)
- `/roll_pid_active` (std_msgs/UInt8) - Shows when roll PID is active
- `/depth_pid_active` (std_msgs/UInt8) - Shows when depth PID is active

### Experiment Guidelines

For best results:
1. **Start at steady state** (vehicle level, no motion)
2. **Apply maximum pitch command** (push joystick all the way up/down)
3. **Hold for 5-10 seconds** (long enough to reach new steady state)
4. **Return to neutral** and repeat in opposite direction
5. **Repeat 3-5 times** for statistical confidence

## Troubleshooting

### "No step inputs detected"
- Your joystick deflections may not reach the 80% threshold
- Try: `--threshold 0.6` to lower the detection threshold
- Or: Check that you held the joystick long enough (>2 seconds)

### "Curve fitting failed"
- The response may not be first-order (check for oscillations, overshoot)
- The step may be too short to capture the full response
- Try recording longer step inputs (5+ seconds)

### Poor R² values
- System may have nonlinear dynamics (flow-dependent effects)
- Multiple PIDs may be fighting each other
- External disturbances (currents, waves) may be large
- Consider filtering the data more aggressively

## Next Steps

After obtaining the time constant:

1. **Compare with simulation**: Does it match your model predictions?
2. **Analyze multiple experiments**: Check consistency across different conditions
3. **Study velocity dependence**: τ likely changes with forward speed
4. **Design improved controller**: Use τ in your PID/LQR tuning

## Related Scripts

- **`extract_and_align_data.py`** - General data extraction for all axes
- **`run_system_identification.py`** - Multi-axis system ID with LQR design
- **`plot_pitch_vs_joystick.py`** - Simple pitch vs joystick plotting

## Questions?

Check the inline comments in `analyze_pitch_dynamics.py` for implementation details.

---
**Author**: System Identification Tool for TUV
**Date**: November 2, 2025
