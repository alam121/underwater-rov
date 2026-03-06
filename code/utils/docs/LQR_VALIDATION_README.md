# LQR Model Split-Sample Validation Guide

## Overview

This guide describes the **split-sample validation methodology** for LQR system identification experiments. This rigorous approach ensures that your identified state-space model accurately represents the ROV dynamics and is suitable for LQR controller design.

## 🎯 Validation Methodology

### The Split-Sample Approach

```
┌─────────────────────────────────────────────────────────────────┐
│                    Collected Experiment Data                    │
│                  (chirp input, multi-axis motion)               │
└───────────────────────┬─────────────────────────────────────────┘
                        │
            ┌───────────┴───────────┐
            │   80% TRAINING DATA   │   20% VALIDATION DATA
            │                       │
            ▼                       ▼
    ┌───────────────┐       ┌───────────────┐
    │  System ID    │       │  Hold for     │
    │  (N4SID)      │       │  Testing      │
    │               │       │               │
    │  Extract:     │       └───────┬───────┘
    │  A, B, C, D   │               │
    └───────┬───────┘               │
            │                       │
            │  Identified Model     │
            │  ẋ = Ax + Bu          │
            │  y = Cx + Du          │
            └───────┬───────────────┘
                    │
                    ▼
            ┌───────────────────────┐
            │  Simulate Model on    │
            │  Validation Input     │
            │                       │
            │  y_sim = sim(A,B,C,D) │
            └───────┬───────────────┘
                    │
                    ▼
            ┌───────────────────────┐
            │  Compare:             │
            │  y_sim vs y_measured  │
            │                       │
            │  Metrics:             │
            │  - NRMSE, R²          │
            │  - RMSE, MAE          │
            │  - Correlation        │
            └───────────────────────┘
```

### Why Split-Sample Validation?

1. **Prevents overfitting**: Model is tested on data it hasn't seen
2. **Assesses generalization**: Can the model predict future behavior?
3. **Builds confidence**: If validation metrics are good, model is trustworthy
4. **Standard practice**: Widely used in system identification literature

### Full-State Model

We identify a 6-state, 4-input model representing the complete ROV dynamics:

**States** (x):
- `surge_vel` - Forward/backward velocity (m/s)
- `sway_vel` - Left/right velocity (m/s)
- `heave_vel` - Up/down velocity (m/s)
- `roll` - Bank angle (rad)
- `pitch` - Nose up/down angle (rad)
- `yaw` - Heading angle (rad)

**Inputs** (u):
- `actuator_0` - Control surface/thruster 0
- `actuator_1` - Control surface/thruster 1
- `actuator_2` - Control surface/thruster 2
- `actuator_3` - Control surface/thruster 3

**State-Space Model**:
```
ẋ = Ax + Bu
y = Cx + Du

where:
  A ∈ ℝ⁶ˣ⁶ (state dynamics matrix)
  B ∈ ℝ⁶ˣ⁴ (input influence matrix)
  C ∈ ℝ⁶ˣ⁶ (output matrix, typically identity)
  D ∈ ℝ⁶ˣ⁴ (direct feedthrough, typically zero)
```

---

## 🚀 Quick Start

### Prerequisites

1. **LQR experiment data** collected using `sysid_lqr_data_collection.py`
2. **MATLAB** installed with System Identification Toolbox
3. Experiment `.mat` files in `~/ROSBAGS/lqr_sysid/`

### Option 1: Interactive Shell Script (Recommended)

```bash
cd ~/code_bases/projection-tuv/code/utils/scripts
./validate_lqr_models.sh
```

This interactive script will:
- Detect all your LQR experiments
- Let you validate a single experiment OR batch process all
- Identify the best model
- Help you design an LQR controller

### Option 2: Direct MATLAB Execution

#### Validate a Single Experiment

```matlab
cd ~/code_bases/projection-tuv/code/utils/analysis

% Validate one experiment (80/20 split)
validate_lqr_model_split_sample('~/ROSBAGS/lqr_sysid/.../sysid_lqr_chirp_20251106_175124.mat');

% With custom options
validate_lqr_model_split_sample('experiment.mat', ...
    'train_fraction', 0.8, ...     % 80/20 split
    'model_order', 6, ...          % 6 states
    'detrend_data', true, ...      % Remove DC offset
    'plot_results', true);         % Generate plots
```

#### Batch Process All Experiments

```matlab
cd ~/code_bases/projection-tuv/code/utils/analysis

% Process all experiments in directory
batch_validate_lqr_experiments('~/ROSBAGS/lqr_sysid');

% This will:
% 1. Find all .mat files
% 2. Run validation on each
% 3. Compare results
% 4. Save best model as BEST_MODEL_rov_lqr_model.mat
```

---

## 📊 Understanding the Results

### Output Files

After running validation, you'll get:

```
~/ROSBAGS/lqr_sysid/sysid_lqr_chirp_YYYYMMDD_HHMMSS_validation/
├── validation_results.mat          # All results (A, B, C, D, metrics)
├── validation_summary.txt          # Text report
├── validation_timeseries.png       # Training vs validation time series
├── validation_scatter.png          # Predicted vs measured scatter
├── validation_residuals.png        # Error analysis
└── model_properties.png            # Pole-zero map, step response, Bode
```

### Validation Metrics

#### NRMSE (Normalized Root Mean Square Error)
```
NRMSE = (1 - RMSE / std(y_measured)) × 100%
```
- **Higher is better** (0% = terrible, 100% = perfect)
- Represents how much better the model is than just using the mean

#### R² (Coefficient of Determination)
```
R² = 1 - Σ(y - ŷ)² / Σ(y - ȳ)²
```
- **Higher is better** (0 = no fit, 1 = perfect fit)
- Fraction of variance explained by the model

#### RMSE (Root Mean Square Error)
```
RMSE = √(mean((y - ŷ)²))
```
- **Lower is better**, in units of the measured signal
- Average magnitude of prediction errors

#### MAE (Mean Absolute Error)
```
MAE = mean(|y - ŷ|)
```
- **Lower is better**, in units of the measured signal
- Average absolute prediction error

#### Correlation
```
ρ = corr(y_measured, y_predicted)
```
- **Higher is better** (-1 to +1, with +1 = perfect)
- Linear relationship strength

### Quality Assessment

The scripts automatically classify model quality:

| Quality | NRMSE | R² | Interpretation |
|---------|-------|-----|----------------|
| **Excellent** | > 70% | > 0.7 | High confidence, suitable for control |
| **Good** | > 50% | > 0.5 | Good fit, acceptable for control |
| **Fair** | > 30% | > 0.3 | Marginal, use with caution |
| **Poor** | < 30% | < 0.3 | Not recommended for control |

### What to Look For

✅ **Good Signs**:
- High NRMSE (> 60%) on validation data
- High R² (> 0.6) on validation data
- Training and validation metrics are similar (no overfitting)
- All eigenvalues have negative real parts (stable model)
- Residuals appear random (white noise)
- Scatter plots show tight clustering around y=x line

⚠️ **Warning Signs**:
- Large gap between training and validation metrics (overfitting)
- Positive real eigenvalues (unstable model)
- Systematic patterns in residuals
- Poor fit for specific states (check which states are problematic)

---

## 🔧 Detailed Workflow

### Step 1: Collect LQR Experiment Data

```bash
cd ~/code_bases/projection-tuv/code/surface-computer

# Start bag recording
ros2 bag record -a -o ~/ROSBAGS/lqr_sysid_$(date +%Y%m%d_%H%M%S)

# Run LQR data collection (chirp input on all actuators)
pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py \
    --duration 120 \
    --min-freq 0.1 \
    --max-freq 2.0
```

This creates:
- ROS bag with all sensor data
- `.mat` file with aligned time series: `sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat`

The `.mat` file contains:
```matlab
time           % Time vector (N×1)
states         % State matrix (N×6): [surge, sway, heave, roll, pitch, yaw]
inputs         % Input matrix (N×4): [act0, act1, act2, act3]
sampling_rate  % Hz
experiment_type% 'chirp' or 'multisine'
state_names    % Cell array of state names
input_names    % Cell array of input names
```

### Step 2: Run Split-Sample Validation

```bash
# Option A: Interactive script
cd ~/code_bases/projection-tuv/code/utils/scripts
./validate_lqr_models.sh
# Choose option 1 (single) or 2 (batch)

# Option B: Direct MATLAB
matlab -batch "cd('~/code_bases/projection-tuv/code/utils/analysis'); \
    validate_lqr_model_split_sample('~/ROSBAGS/lqr_sysid/.../experiment.mat');"
```

### Step 3: Review Validation Results

```bash
# Open text summary
cat ~/ROSBAGS/lqr_sysid/.../experiment_validation/validation_summary.txt

# View plots
eog ~/ROSBAGS/lqr_sysid/.../experiment_validation/validation_*.png
```

**Key Questions**:
1. Is the model stable? (all eigenvalues negative real part)
2. What is the average validation NRMSE? (> 60% is good)
3. What is the average validation R²? (> 0.6 is good)
4. Do residuals look random or show patterns?
5. Which states have the best/worst fit?

### Step 4: Batch Process & Find Best Model

If you have multiple experiments:

```matlab
cd ~/code_bases/projection-tuv/code/utils/analysis
batch_validate_lqr_experiments('~/ROSBAGS/lqr_sysid');
```

This will:
1. Validate all experiments
2. Compare validation metrics
3. **Select best model** (highest NRMSE, stable)
4. Save best model to `BEST_MODEL_rov_lqr_model.mat`
5. Generate comparison plots

### Step 5: Design LQR Controller

Once you have the best model:

```matlab
% Load best model
load('~/ROSBAGS/lqr_sysid/BEST_MODEL_rov_lqr_model.mat');

% Design LQR controller (choose tuning preset)
design_lqr_controller('~/ROSBAGS/lqr_sysid/BEST_MODEL_rov_lqr_model.mat', 'balanced');
% Options: 'conservative', 'balanced', 'aggressive'
```

This computes the optimal LQR gain matrix **K** such that:
```
u = -K * x
```

The script will:
- Solve the LQR problem (minimize J = ∫(x'Qx + u'Ru) dt)
- Check closed-loop stability
- Display gain matrix K
- Plot closed-loop step response and pole locations
- Save gains to `lqr_controller_balanced.mat`

### Step 6: Implement on ROV

Export the K matrix to Python/C++:

**Python**:
```python
import scipy.io
data = scipy.io.loadmat('lqr_controller_balanced.mat')
K = data['K']  # Shape: (4, 6)

# In control loop:
state = np.array([surge_vel, sway_vel, heave_vel, roll, pitch, yaw])
control = -K @ state  # Matrix multiply
actuator_commands = np.clip(control, -1.0, 1.0)  # Saturate
```

**C++**:
```cpp
// Copy K matrix values (4×6)
Eigen::Matrix<double, 4, 6> K;
K << k00, k01, k02, k03, k04, k05,
     k10, k11, k12, k13, k14, k15,
     k20, k21, k22, k23, k24, k25,
     k30, k31, k32, k33, k34, k35;

// In control loop:
Eigen::Vector<double, 6> state(surge, sway, heave, roll, pitch, yaw);
Eigen::Vector<double, 4> control = -K * state;

// Apply saturation and send to actuators
```

---

## 📈 Advanced Topics

### Adjusting Train/Validation Split

Default is 80/20, but you can change:

```matlab
% Use 70% for training, 30% for validation
validate_lqr_model_split_sample('experiment.mat', 'train_fraction', 0.7);
```

**Guidelines**:
- More training data → better model estimation
- More validation data → more reliable validation metrics
- For long experiments (> 120s), 80/20 is fine
- For short experiments (< 60s), consider 70/30

### Model Order Selection

Default is 6 states (full state model). You can try different orders:

```matlab
% Try 4th-order model (reduced complexity)
validate_lqr_model_split_sample('experiment.mat', 'model_order', 4);

% Try 8th-order model (capture more dynamics)
validate_lqr_model_split_sample('experiment.mat', 'model_order', 8);
```

**Trade-offs**:
- Lower order → simpler, faster, but may miss dynamics
- Higher order → more complex, may overfit, harder to interpret
- Use AIC/BIC metrics to select order objectively

### Detrending and Scaling

Data is automatically detrended (DC offset removed) to focus on dynamics:

```matlab
% Disable detrending (keep absolute values)
validate_lqr_model_split_sample('experiment.mat', 'detrend_data', false);
```

This is useful if you want the model to capture steady-state offsets.

### Interpreting Eigenvalues

Eigenvalues reveal system dynamics:

**Real Eigenvalues**:
```
λ = -0.5  →  τ = 2 seconds (time constant)
```
- Indicates exponential decay/growth
- Negative = stable mode
- Time constant: τ = -1/λ

**Complex Eigenvalues**:
```
λ = -0.3 ± 1.5i  →  f = 0.24 Hz, ζ = 0.20 (lightly damped)
```
- Indicates oscillatory mode
- Frequency: f = |imag(λ)| / (2π)
- Damping: ζ = -real(λ) / |λ|

**Stability Requirement**:
- All eigenvalues must have `real(λ) < 0`
- If any `real(λ) > 0`, system is unstable (open-loop)

---

## 🛠️ Troubleshooting

### Issue: Low Validation NRMSE (< 40%)

**Possible Causes**:
1. **Poor excitation signal**: Chirp frequency range too narrow
2. **Noisy sensors**: IMU/DVL noise overwhelming dynamics
3. **Nonlinear behavior**: Linear model can't capture vehicle dynamics
4. **External disturbances**: Currents, depth changes during experiment
5. **Wrong model order**: Try 4 or 8 states instead of 6

**Solutions**:
- Re-collect data with better chirp (wider frequency range)
- Filter sensor data before system ID
- Collect data in calmer conditions
- Try different model orders

### Issue: Unstable Model (positive eigenvalues)

**This is actually expected for open-loop ROV dynamics!**

ROVs are often unstable in open-loop (especially roll, yaw). The LQR controller will stabilize the system.

**What to check**:
- Are eigenvalues only *slightly* positive? (< 0.1) → OK
- Are eigenvalues highly positive? (> 1.0) → May indicate bad model

**If highly unstable**:
- Check data quality
- Try lower model order
- Ensure sensors are calibrated

### Issue: Training Good, Validation Poor

**This is overfitting!**

The model memorized training data but doesn't generalize.

**Solutions**:
- Use lower model order (e.g., 4 instead of 6)
- Collect longer experiments (> 120s)
- Use different excitation signal (multisine instead of chirp)
- Add regularization (not directly supported, but can modify ssest options)

### Issue: Residuals Show Patterns (Not Random)

**Indicates model mismatch**

If residuals have structure (oscillations, trends), the model is missing dynamics.

**Solutions**:
- Increase model order
- Check if specific states are poorly modeled
- Consider nonlinear identification (beyond scope of this tool)

### Issue: MATLAB Error "Rank Deficiency"

**System is not fully observable or controllable**

**Causes**:
- Insufficient excitation (some modes not excited)
- Sensor failures (some states not measured)
- Redundant actuators (actuators do the same thing)

**Solutions**:
- Check that all actuators were active during experiment
- Verify all sensor data is present in .mat file
- Try simpler model (fewer states)

---

## 📚 References

### System Identification

- **Ljung, L.** (1999). *System Identification: Theory for the User*. Prentice Hall.
- **Overschee, P. V., & De Moor, B.** (1996). *Subspace Identification for Linear Systems*. Springer.

### LQR Control

- **Anderson, B. D., & Moore, J. B.** (2007). *Optimal Control: Linear Quadratic Methods*. Dover.
- **Bryson, A. E., & Ho, Y. C.** (1975). *Applied Optimal Control*. Taylor & Francis.

### Model Validation

- **Pintelon, R., & Schoukens, J.** (2012). *System Identification: A Frequency Domain Approach*. Wiley.
- **Goodwin, G. C., & Payne, R. L.** (1977). *Dynamic System Identification: Experiment Design and Data Analysis*. Academic Press.

---

## 📝 File Inventory

### MATLAB Scripts

| File | Purpose |
|------|---------|
| `validate_lqr_model_split_sample.m` | Single experiment validation (80/20 split) |
| `batch_validate_lqr_experiments.m` | Batch process all experiments, find best |
| `design_lqr_controller.m` | Design LQR gains from identified model |
| `extract_lqr_model.m` | Legacy: extract A/B without validation |

### Shell Scripts

| File | Purpose |
|------|---------|
| `validate_lqr_models.sh` | Interactive wrapper for validation workflow |

### Python Scripts (Data Collection)

| File | Purpose |
|------|---------|
| `sysid_lqr_data_collection.py` | Collect chirp/multisine data for LQR ID |

### Documentation

| File | Purpose |
|------|---------|
| `LQR_VALIDATION_README.md` | This file (comprehensive guide) |
| `SYSID_EXPERIMENTS_README.md` | Guide for pitch/depth/roll PID experiments |
| `CHANGELOG_ROADMAP.md` | Project history and roadmap |

---

## ✅ Validation Checklist

Before deploying an LQR controller, verify:

- [ ] Validation NRMSE > 60% (average across all states)
- [ ] Validation R² > 0.6 (average across all states)
- [ ] All model eigenvalues have negative real part (or only slightly positive)
- [ ] Training and validation metrics are similar (< 10% difference)
- [ ] Residuals appear random (no systematic patterns)
- [ ] Closed-loop eigenvalues have negative real parts (stable controller)
- [ ] Closed-loop step response is reasonable (no huge overshoot)
- [ ] Gain matrix K has reasonable magnitudes (not extreme values)
- [ ] Controller has been tested in simulation first
- [ ] Manual override is ready during initial vehicle tests

---

**Last Updated**: November 6, 2025  
**Author**: ROV LQR System Identification Tools  
**Location**: `code/utils/docs/LQR_VALIDATION_README.md`
