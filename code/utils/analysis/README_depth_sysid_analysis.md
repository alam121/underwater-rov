# Depth System Identification Analysis Guide

This guide explains how to analyze your depth sysid experiments to characterize the depth control dynamics.

## Quick Start

### 1. Run Full System Characterization

The main analysis script (`characterize_depth_sysid.py`) fits both first-order and second-order models to your depth step responses:

```bash
cd ~/code_bases/projection-tuv/code/surface-computer

# Analyze a specific depth experiment
pixi run python3 ../utils/analysis/characterize_depth_sysid.py \
    ~/ROSBAGS/depth_sysid_20251110_145414.../depth_sysid_..._.db3

# With custom parameters (shorter steps, smaller magnitude)
pixi run python3 ../utils/analysis/characterize_depth_sysid.py \
    ~/ROSBAGS/experiment.db3 \
    --min-step-duration 3 \
    --step-threshold 0.1 \
    --output ./my_depth_analysis
```

### 2. Understanding the Output

The script creates a timestamped analysis directory containing:

- **`aligned_data.csv`**: Time-aligned sensor data (depth, setpoints, vertical velocity)
- **`step_response_N.png`**: Detailed plots for each step with:
  - First-order and second-order model fits
  - Residual analysis
  - Vertical velocity (if DVL data available)
  - Model comparison statistics (R², RMSE, AIC, BIC)
- **`summary_statistics.txt`**: Comprehensive results including:
  - Model selection (which model fits better)
  - Time constants, natural frequencies, damping ratios
  - Gain values, settling times, rise times
  - Recommendations for PID controller gains
- **`all_steps_overview.png`**: Overview of all detected steps in the experiment

## System Models

### First-Order Model
```
z(s) / z_cmd(s) = K / (τs + 1)
```

Parameters:
- **K**: Steady-state gain (m/command)
- **τ**: Time constant (seconds)

Characteristics:
- Simple, single time scale
- No overshoot
- Exponential response
- Settling time ≈ 3τ (95%)
- Rise time ≈ 2.2τ (10%-90%)

**Common for depth control** due to:
- Buoyancy provides strong damping
- Large added mass in vertical direction
- Ballast/actuator response is typically overdamped

### Second-Order Model
```
z(s) / z_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
```

Parameters:
- **ωₙ**: Natural frequency (rad/s)
- **ζ**: Damping ratio (dimensionless)
- **K**: Steady-state gain (m/command)

Damping Types:
- **Underdamped** (ζ < 1): Oscillatory, overshoot (rare for depth)
- **Critically damped** (ζ = 1): Fastest non-oscillatory
- **Overdamped** (ζ > 1): Slow, no overshoot (most common for depth)

**Use second-order if:**
- You observe overshoot or oscillations
- Fast actuators with less damping
- Need better model for prediction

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

## Analyzing Your Depth Experiments

Based on your bag files, you ran systematic PID tuning experiments:

```bash
# Example: Analyze one of your experiments
cd ~/code_bases/projection-tuv/code/surface-computer

pixi run python3 ../utils/analysis/characterize_depth_sysid.py \
    ~/ROSBAGS/depth_sysid_20251110_145414_steps-4_magnitude-0.3_duration-5_initial-depth-0.8_pid-80_1_0/depth_sysid_*.db3
```

### Batch Analysis Across Multiple Experiments

To compare different PID gains systematically:

```bash
cd ~/code_bases/projection-tuv/code/surface-computer

# Analyze all your depth experiments
for bag in ~/ROSBAGS/depth_sysid_*/depth_sysid_*.db3; do
    echo "Analyzing $bag..."
    pixi run python3 ../utils/analysis/characterize_depth_sysid.py "$bag"
done

# Then compare results across experiments
echo "=== Summary of All Experiments ==="
grep "Time constant" ~/ROSBAGS/depth_sysid_*/depth_analysis_*/summary_statistics.txt
grep "Damping ratio" ~/ROSBAGS/depth_sysid_*/depth_analysis_*/summary_statistics.txt
```

### Creating a Comparison Table

```bash
# Extract key metrics for each PID configuration
cd ~/ROSBAGS
echo "Experiment,Kp,Ki,Kd,Time_Constant,R2" > depth_tuning_comparison.csv

for dir in depth_sysid_*_pid-*; do
    # Extract PID values from directory name
    pid=$(echo $dir | grep -oP 'pid-\K[^_]+')
    
    # Extract metrics from summary
    if [ -f $dir/depth_analysis_*/summary_statistics.txt ]; then
        summary=$dir/depth_analysis_*/summary_statistics.txt
        tau=$(grep "Time constant" $summary | head -1 | grep -oP '\d+\.\d+')
        r2=$(grep "R²:" $summary | head -1 | grep -oP '\d+\.\d+')
        echo "$dir,$pid,$tau,$r2" >> depth_tuning_comparison.csv
    fi
done

echo "Comparison saved to depth_tuning_comparison.csv"
```

## Troubleshooting

### No steps detected

If the script doesn't detect your step responses:

1. **Check your data**: Look at `aligned_data.csv` to see depth changes
2. **Lower thresholds**:
   ```bash
   --min-step-duration 2 --step-threshold 0.05
   ```
3. **Verify setpoint topic**: Make sure `/set_depth` is being published

### Poor model fits (low R²)

- Your data might have noise → increase filtering
- Vehicle might have nonlinear behavior → try smaller steps
- External disturbances → check water currents, pitch angle changes
- **Depth sensor drift** → calibrate pressure sensor

### Inconsistent results across steps

- Normal for real systems with varying conditions
- Look at the summary statistics (mean ± std) for overall behavior
- Consider environmental factors:
  - Water depth (bottom effects)
  - Pitch angle (affects buoyancy distribution)
  - Forward velocity (dynamic effects)
  - Battery state (actuator performance)

## Using Results for Controller Design

### If First-Order is Best (Most Common for Depth)

Use Ziegler-Nichols tuning rules for first-order systems:
```
Kp = 0.9 / (K * τ)
Ki = Kp / (3τ)
Kd = Kp * τ / 2
```

**Conservative tuning** (recommended for underwater vehicles):
```
Kp = 0.6 / (K * τ)   # Reduce overshoot
Ki = Kp / (4τ)        # Slower integral action
Kd = Kp * τ / 3       # Moderate derivative
```

### If Second-Order is Best

For desired closed-loop poles at ζ_cl and ω_cl:
```
Kp = (2ζ_cl * ω_cl - 2ζ * ωₙ) / K
Kd = (1/ωₙ² - 1/ω_cl²) / K  
Ki = (tune for steady-state error)
```

Or use the identified ωₙ and ζ with model-based control (LQR, MPC, etc.)

### Practical PID Tuning Sequence

Based on your experiments, I can see you were systematically varying gains. Here's the recommended approach:

1. **Find P gain first** (I=0, D=0):
   - Increase P until you get ~10% overshoot
   - Your experiments show: P ~ 80-100 range

2. **Add I gain** (for steady-state error):
   - Start with Ki = Kp / (3τ)
   - Your experiments: I ~ 1-10 range
   - Be careful: too much I causes oscillations

3. **Add D gain** (for damping):
   - Start with Kd = Kp * τ / 4
   - Increase until overshoot is acceptable
   - Your experiments: D=0 (no derivative used yet)

4. **Fine-tune iteratively**:
   - Compare time constants across experiments
   - Choose PID set with best R², lowest settling time
   - Validate in different depth ranges

## Example Workflow

```bash
# 1. Run systematic PID experiments (you already did this!)
cd ~/code_bases/projection-tuv/code/utils/scripts
./run_sysid_experiment.sh depth --steps 4 --magnitude 0.3 --duration 5 --initial-depth 0.8 --pid 80 1 0

# 2. Analyze each experiment
cd ~/code_bases/projection-tuv/code/surface-computer
pixi run python3 ../utils/analysis/characterize_depth_sysid.py \
    ~/ROSBAGS/depth_sysid_*/depth_sysid_*.db3

# 3. Review all results
cat ~/ROSBAGS/depth_sysid_*/depth_analysis_*/summary_statistics.txt

# 4. Pick best PID gains based on:
#    - Highest R² (best fit)
#    - Shortest settling time
#    - No overshoot
#    - Consistent across steps

# 5. Validate chosen gains in new experiment
./run_sysid_experiment.sh depth --steps 5 --magnitude 0.5 --duration 10 --pid 80 5 0
```

## Advanced: Multi-Experiment Visualization

Create a Python script to compare all experiments:

```python
import pandas as pd
import matplotlib.pyplot as plt
import glob

# Load all summary files
results = []
for summary_file in glob.glob('~/ROSBAGS/depth_sysid_*/depth_analysis_*/summary_statistics.txt'):
    # Parse PID from directory name
    # Parse metrics from summary file
    # Append to results list
    pass

# Create comparison plots
df = pd.DataFrame(results)
fig, axes = plt.subplots(2, 2, figsize=(12, 10))

axes[0, 0].scatter(df['Kp'], df['settling_time'])
axes[0, 0].set_xlabel('Proportional Gain (Kp)')
axes[0, 0].set_ylabel('Settling Time (s)')

axes[0, 1].scatter(df['Ki'], df['overshoot'])
axes[0, 1].set_xlabel('Integral Gain (Ki)')
axes[0, 1].set_ylabel('Overshoot (%)')

axes[1, 0].scatter(df['Kp'], df['R2'])
axes[1, 0].set_xlabel('Proportional Gain (Kp)')
axes[1, 0].set_ylabel('R² (Fit Quality)')

axes[1, 1].scatter(df['time_constant'], df['settling_time'])
axes[1, 1].set_xlabel('Time Constant (s)')
axes[1, 1].set_ylabel('Settling Time (s)')

plt.tight_layout()
plt.savefig('depth_pid_tuning_comparison.png')
```

## Tips for Better System ID

1. **Use consistent conditions**: Same initial depth, similar forward speed
2. **Multiple step sizes**: Try 0.2m, 0.3m, 0.5m to check linearity
3. **Both directions**: Test depth-increase and depth-decrease
4. **Sufficient duration**: Allow 3-5 time constants to settle (~15-20s for depth)
5. **Record everything**: Depth, DVL, IMU, pitch, servos, PIDs
6. **Avoid pitch coupling**: Keep pitch near zero during depth tests
7. **Document conditions**: Water depth (bottom clearance), battery voltage, payload

## References

- First-order system identification: classical step response analysis
- Second-order system characterization: damping ratio and natural frequency
- Model selection: Akaike (AIC) and Bayesian (BIC) information criteria
- PID tuning: Ziegler-Nichols, Cohen-Coon, model-based methods
- Depth control specifics: buoyancy effects, pressure sensor dynamics

---

**Created**: November 10, 2025  
**For use with**: Towed underwater vehicle depth controller tuning experiments
