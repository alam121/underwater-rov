# Pitch System Identification Analysis Guide

This guide explains how to analyze your pitch sysid experiments to characterize the pitch dynamics.

## Quick Start

### 1. Visualize Your Experiment Data

First, look at what's in your bag to understand the step responses:

```bash
cd ~/code_bases/projection-tuv/code/surface-computer

# Quick visualization
pixi run python3 ../utils/analysis/plot_imu_and_setpoints.py \
    ~/ROSBAGS/pitch_sysid_YYYYMMDD_HHMMSS/pitch_sysid_..._.db3
```

### 2. Run Full System Characterization

The main analysis script (`characterize_pitch_sysid.py`) fits both first-order and second-order models to your step responses:

```bash
cd ~/code_bases/projection-tuv/code/surface-computer

# Analyze a specific experiment
pixi run python3 ../utils/analysis/characterize_pitch_sysid.py \
    ~/ROSBAGS/pitch_sysid_20251104_171037.../pitch_sysid_..._.db3

# With custom parameters
pixi run python3 ../utils/analysis/characterize_pitch_sysid.py \
    ~/ROSBAGS/experiment.db3 \
    --min-step-duration 8 \
    --step-threshold 2.0 \
    --output ./my_analysis_results
```

### 3. Understanding the Output

The script creates a timestamped analysis directory containing:

- **`aligned_data.csv`**: Time-aligned sensor data (pitch angle, pitch rate, setpoints)
- **`step_response_N.png`**: Detailed plots for each step with:
  - First-order and second-order model fits
  - Residual analysis
  - Pitch rate (angular velocity)
  - Model comparison statistics (R², RMSE, AIC, BIC)
- **`summary_statistics.txt`**: Comprehensive results including:
  - Model selection (which model fits better)
  - Time constants, natural frequencies, damping ratios
  - Gain values, settling times, rise times
  - Recommendations for controller design

## System Models

### First-Order Model
```
θ(s) / θ_cmd(s) = K / (τs + 1)
```

Parameters:
- **K**: Steady-state gain (deg/command)
- **τ**: Time constant (seconds)

Characteristics:
- Simple, single time scale
- No overshoot
- Exponential response
- Settling time ≈ 3τ (95%)
- Rise time ≈ 2.2τ (10%-90%)

### Second-Order Model
```
θ(s) / θ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
```

Parameters:
- **ωₙ**: Natural frequency (rad/s)
- **ζ**: Damping ratio (dimensionless)
- **K**: Steady-state gain (deg/command)

Damping Types:
- **Underdamped** (ζ < 1): Oscillatory, overshoot
- **Critically damped** (ζ = 1): Fastest non-oscillatory
- **Overdamped** (ζ > 1): Slow, no overshoot

## Model Selection

The script uses statistical criteria to select the best model:

- **AIC** (Akaike Information Criterion): Lower is better
- **BIC** (Bayesian Information Criterion): Lower is better, penalizes complexity more
- **R²**: Goodness of fit (higher is better, 1.0 = perfect)
- **RMSE**: Root mean square error (lower is better)

**Decision rules:**
- If BIC_diff > 10: Second-order strongly preferred
- If BIC_diff > 2: Second-order preferred  
- If BIC_diff < -10: First-order strongly preferred (simpler)
- If BIC_diff < -2: First-order preferred (simpler)
- Otherwise: First-order preferred (principle of parsimony)

## Troubleshooting

### No steps detected

If the script doesn't detect your step responses:

1. **Check your data**: Look at `aligned_data.csv` to see pitch changes
2. **Lower thresholds**:
   ```bash
   --min-step-duration 5 --step-threshold 1.0
   ```
3. **Manual specification**: Edit the script to hard-code time ranges if needed

### Poor model fits (low R²)

- Your data might have noise → increase filtering
- Vehicle might have nonlinear behavior → try smaller steps
- External disturbances → check depth changes, water currents

### Inconsistent results across steps

- Normal for real systems with varying conditions
- Look at the summary statistics (mean ± std) for overall behavior
- Consider environmental factors (depth, speed, orientation)

## Using Results for Controller Design

### If First-Order is Best

Use Ziegler-Nichols or similar tuning rules:
```
Kp = 0.9 / (K * τ)
Ki = Kp / (3τ)
Kd = Kp * τ / 2
```

### If Second-Order is Best

For desired closed-loop poles at ζ_cl and ω_cl:
```
Kp = (2ζ_cl * ω_cl - 2ζ * ωₙ) / K
Kd = (1/ωₙ² - 1/ω_cl²) / K  
Ki = (tune for steady-state error)
```

Or use the identified ωₙ and ζ with model-based control (LQR, MPC, etc.)

## Example Workflow

```bash
# 1. Run your experiment using sysid_pitch_controller.py
cd ~/code_bases/projection-tuv/code/surface-computer
pixi run python3 ../utils/controllers/sysid_pitch_controller.py \
    --steps 4 --duration 15 --magnitude 5 --pid 0.04 0.04 0

# 2. Start bag recording BEFORE running the experiment
ros2 bag record -a -o ~/ROSBAGS/pitch_sysid_$(date +%Y%m%d_%H%M%S)

# 3. After experiment, analyze the bag
pixi run python3 ../utils/analysis/characterize_pitch_sysid.py \
    ~/ROSBAGS/pitch_sysid_YYYYMMDD_HHMMSS/pitch_sysid_..._.db3

# 4. Review results
cat ~/ROSBAGS/pitch_sysid_YYYYMMDD_HHMMSS/analysis_*/summary_statistics.txt
```

## Advanced: Batch Analysis

To analyze multiple experiments and compare:

```bash
for bag in ~/ROSBAGS/pitch_sysid_*/pitch_sysid_*.db3; do
    echo "Analyzing $bag..."
    pixi run python3 ../utils/analysis/characterize_pitch_sysid.py "$bag"
done

# Then compare summary_statistics.txt files
grep "First-Order" ~/ROSBAGS/pitch_sysid_*/analysis_*/summary_statistics.txt
```

## Tips for Better System ID

1. **Use consistent conditions**: Same depth, similar speed
2. **Multiple step sizes**: Try 5°, 10°, 15° to check linearity
3. **Both directions**: Test pitch-up and pitch-down
4. **Sufficient duration**: Allow 3-5 time constants to settle
5. **Record everything**: IMU, depth, DVL, servos, PIDs
6. **Disable conflicting controllers**: Turn off depth PID for pitch-only ID
7. **Document conditions**: Water temperature, battery voltage, payload

## References

- First-order system identification: classical step response analysis
- Second-order system characterization: damping ratio and natural frequency
- Model selection: Akaike (AIC) and Bayesian (BIC) information criteria
- PID tuning: Ziegler-Nichols, Cohen-Coon, model-based methods
