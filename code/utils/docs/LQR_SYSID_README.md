````markdown
# LQR System Identification Workflow - TOWED Underwater Vehicle

This directory contains tools for collecting experimental data and extracting the state-space model (A and B matrices) needed for LQR controller design **specifically for a TOWED underwater vehicle**.

## CRITICAL: Towed Vehicle Dynamics

**Your vehicle is TOWED by a surface boat** - this fundamentally changes the system identification approach:

- **NO surge (forward) thrust**: Forward velocity is provided by towing, not by the vehicle
- **Surge velocity is an EXOGENOUS INPUT**: Measured but not controlled
- **Surface boat speed = operating point**: The linearization point is the constant towing speed
- **5 controllable states**: sway, heave, roll, pitch, yaw (surge excluded from control)
- **3 control inputs**: roll, pitch, yaw commands (mapped to control surfaces/servos)

## System Model for Towed Vehicle

**Reduced-Order Model:**
```
ẋ = Ax + Bu + E*v_surge
```

Where:
- **States (x):** `[sway_vel, heave_vel, roll, pitch, yaw]ᵀ` (5 controllable states)
- **Inputs (u):** `[roll_cmd, pitch_cmd, yaw_cmd]ᵀ` (3 control inputs)
- **v_surge:** Towing speed from surface boat (exogenous input, measured by DVL)
- **E:** Disturbance/coupling matrix (how surge velocity affects other dynamics)

**Key Physics:**
- Control surfaces create sway/heave forces and roll/pitch/yaw moments
- Forward motion creates cross-coupling (e.g., yaw angle → sideforce due to forward speed)
- Pitch angle affects lift/drag, coupling to heave and pitch moment
- The model is linearized around **constant towing speed**

## Quick Start

### 1. Run Data Collection Experiment

**IMPORTANT:** This experiment runs in **open-loop mode** (all PIDs disabled). Ensure:
- Vehicle is in a safe test environment with clearance
- You have manual override capability
- **Surface boat operator is briefed and ready to maintain CONSTANT speed**
- Someone is monitoring the vehicle

**COORDINATION WITH SURFACE BOAT:**
- Surface boat must maintain **constant speed** throughout the experiment
- Typical towing speeds: 1.0 - 2.0 m/s (adjust based on sea state and vehicle)
- Avoid sudden speed changes or course changes during data collection
- Monitor DVL readings to verify towing speed is steady (std dev < 10% of mean)

```bash
# Basic chirp experiment for towed vehicle
# NOTE: --nominal-speed should match surface boat's target speed
python3 sysid_lqr_data_collection.py --experiment chirp \
    --duration 120 \
    --freq-range 0.1 5.0 \
    --amplitude 50 \
    --nominal-speed 1.5

# Conservative test (shorter duration, lower amplitude)
python3 sysid_lqr_data_collection.py --experiment chirp \
    --duration 60 \
    --freq-range 0.2 3.0 \
    --amplitude 30 \
    --nominal-speed 1.5

# Faster multisine experiment (excites multiple frequencies simultaneously)
python3 sysid_lqr_data_collection.py --experiment multisine \
    --duration 60 \
    --freq-range 0.1 5.0 \
    --amplitude 50 \
    --nominal-speed 1.5
```

The script will:
- Disable all PID controllers
- Send excitation signals to control surfaces (roll/pitch/yaw commands)
- Record high-rate (200 Hz) sensor data including towing speed from DVL
- Save data to `./sysid_data/sysid_lqr_EXPERIMENT_TIMESTAMP.mat`

### 2. Extract A and B Matrices in MATLAB (Towed Vehicle)

```matlab
% Load the data
>> cd /path/to/projection-tuv/code/utils/analysis
>> data = load('../controllers/sysid_data/sysid_lqr_chirp_20251106_123456.mat');

% IMPORTANT: Verify towing speed consistency
>> surge_vel = data.states(:, 6);  % Last column is surge (towing speed)
>> mean_tow_speed = mean(surge_vel)
>> std_tow_speed = std(surge_vel)
>> cv_tow_speed = std_tow_speed / mean_tow_speed  % Coefficient of variation

% For good data quality, cv_tow_speed should be < 0.1 (< 10% variation)
% If variation is too high, repeat experiment with better boat speed control

% Extract controllable states (exclude surge)
>> controllable_states = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]
>> control_inputs = data.inputs(:, 1:3);       % [roll_cmd, pitch_cmd, yaw_cmd]

% Create identification data object
>> dt = 1 / data.sampling_rate;
>> exp_data = iddata(controllable_states, control_inputs, dt);
>> exp_data.InputName = {'roll_cmd', 'pitch_cmd', 'yaw_cmd'};
>> exp_data.OutputName = {'sway_vel', 'heave_vel', 'roll', 'pitch', 'yaw'};

% Estimate 5-state continuous-time model
>> sys_c = ssest(exp_data, 5, 'Form', 'free', 'Ts', 0);

% Extract A and B matrices
>> [A, B, C, D] = ssdata(sys_c);

% Save the model with towing speed info
>> save('tuv_lqr_model.mat', 'A', 'B', 'C', 'D', 'mean_tow_speed', 'std_tow_speed');

% Check model quality
>> compare(exp_data, sys_c)  % Should show >60% fit for good quality
```

### 3. Design LQR Controller (Towed Vehicle)

```matlab
% Load the model
>> load('tuv_lqr_model.mat');

% Define cost matrices
% Q penalizes state deviations (larger = more important)
% R penalizes control effort (larger = less aggressive)

% For towed vehicle (5 states: sway, heave, roll, pitch, yaw)
% Example: prioritize attitude control over velocity damping
>> Q = diag([1, 1, 10, 10, 10]);  % Heavy penalty on roll/pitch/yaw
>> R = diag([1, 1, 1]);            % Equal weight on roll/pitch/yaw commands

% Compute optimal LQR gain matrix K
>> K = lqr(A, B, Q, R);  % K is 3×5 matrix

% Verify closed-loop stability
>> A_cl = A - B*K;
>> eig_cl = eig(A_cl);
>> if all(real(eig_cl) < 0)
      fprintf('✓ Closed-loop system is stable!\n');
      fprintf('  Operating point: %.2f m/s towing speed\n', mean_tow_speed);
   else
      fprintf('⚠️  Warning: Closed-loop system is unstable\n');
   end

% Save the gains with operating point info
>> save('lqr_gains_tuv.mat', 'K', 'Q', 'R', 'A_cl', 'eig_cl', 'mean_tow_speed');
```

### 4. Implement on Your Towed Vehicle

The LQR control law for a towed vehicle is:
```
u = -K * x
```

Where:
- `u` is the 3-element control command vector: `[roll_cmd, pitch_cmd, yaw_cmd]ᵀ`
- `K` is the LQR gain matrix (3×5)
- `x` is the current 5-element state vector: `[sway_vel, heave_vel, roll, pitch, yaw]ᵀ`

**IMPORTANT NOTES:**
1. **No surge control**: Forward speed is set by the surface boat, not by LQR
2. **Operating point dependency**: The LQR gains are valid around the towing speed used during identification (stored as `mean_tow_speed`)
3. **Speed variation tolerance**: If actual towing speed varies ±20% from the identification speed, consider gain scheduling or adaptive control
4. **Coordinate with boat operator**: LQR controller performance depends on steady towing speed

## Experiment Types

### Overview for Nonlinear Systems

**Towed underwater vehicles are HIGHLY NONLINEAR** due to:
- Hydrodynamic drag (scales with v²)
- Lift forces (depend on angle of attack and speed)
- Cross-coupling terms (yaw → sideforce, pitch → lift)
- Control surface effectiveness (varies with speed and deflection)

For better identification of nonlinear systems:

### Chirp (Recommended for Linear Approximation)
Sine wave with frequency sweeping from f_min to f_max. Excellent for:
- Initial system characterization
- Wide frequency response coverage
- Easy to interpret results

```bash
python3 sysid_lqr_data_collection.py --experiment chirp --duration 120 --freq-range 0.1 5.0
```

### Multisine (Faster)
Sum of multiple sine waves at different frequencies. Good for:
- Faster data collection
- Exciting multiple modes simultaneously
- When you're time-constrained

```bash
python3 sysid_lqr_data_collection.py --experiment multisine --duration 60 --freq-range 0.1 5.0
```

### Step (Simple)
Step inputs to each actuator. Good for:
- Validating basic dynamics
- Checking actuator response
- Quick sanity checks

```bash
python3 sysid_lqr_data_collection.py --experiment step --duration 60 --amplitude 50
```

### PRBS (Pseudo-Random Binary Sequence) - **BEST for Nonlinear Systems**
Random switching between ±amplitude. **Strongly recommended for towed vehicles!**

**Advantages for nonlinear identification:**
- Excites all frequencies simultaneously (like multisine)
- Better persistent excitation than chirp
- Reveals nonlinearities through higher-order analysis
- More robust to noise and disturbances
- Industry standard for nonlinear system ID

**Why it's better for your vehicle:**
- Hydrodynamic forces are nonlinear (drag ∝ v²)
- Control surfaces have nonlinear effectiveness
- PRBS provides richer data for capturing these effects

```bash
python3 sysid_lqr_data_collection.py --experiment prbs \
    --duration 120 \
    --freq-range 0.5 3.0 \
    --amplitude 50 \
    --nominal-speed 1.5
```

**Key Parameters:**
- `--freq-range`: Controls switching rate (0.5-3.0 Hz recommended)
- Higher freq_min = faster switches (more aggressive)
- Use longer duration (120-180s) for better statistics

### PRBS (Pseudo-Random Binary Sequence)
Random switching between ±amplitude. Good for:
- Nonlinear system identification
- Checking for nonlinearities
- Advanced applications

```bash
python3 sysid_lqr_data_collection.py --experiment prbs --duration 90 --freq-range 0.5 3.0
```

## Important Parameters

### Amplitude (`--amplitude`)
- Actuator command magnitude (units depend on your interface)
- **Too small:** Signal drowned by noise, poor identification
- **Too large:** Nonlinear effects dominate, linear model invalid
- **For nonlinear systems:** Use multiple experiments with different amplitudes!

**Recommended approach for towed vehicles:**
```bash
# Small amplitude - capture near-linear regime
python3 sysid_lqr_data_collection.py --experiment prbs \
    --amplitude 20 --duration 120 --nominal-speed 1.5

# Medium amplitude - nominal operating range
python3 sysid_lqr_data_collection.py --experiment prbs \
    --amplitude 50 --duration 120 --nominal-speed 1.5

# Large amplitude - explore nonlinear regime (use with caution)
python3 sysid_lqr_data_collection.py --experiment prbs \
    --amplitude 80 --duration 120 --nominal-speed 1.5
```

Then in MATLAB, you can:
1. Compare models from different amplitudes
2. Use weighted averaging
3. Identify amplitude-dependent nonlinearities

### Frequency Range (`--freq-range F_MIN F_MAX`)
- **F_MIN:** Lowest frequency to excite (Hz)
  - Too low: experiment takes forever
  - Recommended: 0.1 Hz (captures slow dynamics)
  
- **F_MAX:** Highest frequency to excite (Hz)
  - Too high: exceeds actuator/sensor bandwidth
  - Recommended: 5.0 Hz (well below typical 200 Hz loop rate)

### Amplitude (`--amplitude`)
- Actuator command magnitude (units depend on your interface)
- **Too small:** Signal drowned by noise, poor identification
- **Too large:** Nonlinear effects, unsafe motion
- **Recommended:** Start with 30-50, adjust based on vehicle response

### Duration (`--duration`)
- Experiment length in seconds
- **For nonlinear systems: LONGER IS BETTER**
- **Chirp/Multisine:** 60-120s (capture frequency sweep)
- **PRBS:** 120-180s (need statistical richness)
- **Step:** 40-60s

**Why longer duration helps nonlinear identification:**
- More data → better statistics → more reliable model
- Captures transient and steady-state behavior
- Averages out measurement noise
- Reveals time-varying dynamics

### Nominal Speed (`--nominal-speed`)
- **CRITICAL FOR TOWED VEHICLE**: This should match the surface boat's target towing speed
- The linearization is performed around this operating point
- **Too slow (<0.5 m/s):** Poor controllability, model may not capture dynamic effects
- **Too fast (>3.0 m/s):** Increased nonlinearities, higher risk
- **Recommended:** 1.0-2.0 m/s (typical towing speeds)
- **MUST coordinate with boat operator** to maintain this speed during experiment

## Safety Checklist (Towed Vehicle)

Before running experiments:
- [ ] Vehicle in open water / large test tank
- [ ] No obstacles within 5+ meters
- [ ] Manual override tested and ready
- [ ] Someone monitoring vehicle at all times
- [ ] **Surface boat operator briefed on constant speed requirement**
- [ ] **Towing cable length and strength verified**
- [ ] **Communication with boat operator established**
- [ ] Communication link (vehicle to shore) verified
- [ ] Emergency stop procedure reviewed
- [ ] Battery level adequate (>50%)
- [ ] Start with small amplitude (30) and short duration (30s)
- [ ] **Verify DVL is providing good velocity measurements**

## Optimizing Identification for Highly Nonlinear Systems

### The Challenge

Towed underwater vehicles are **highly nonlinear** due to:
1. **Quadratic drag:** F_drag ∝ v² (not linear in velocity)
2. **Lift forces:** Depend nonlinearly on angle of attack and speed
3. **Cross-coupling:** Yaw creates sideforce (magnitude depends on forward speed)
4. **Control effectiveness:** Varies with deflection angle (stall, saturation)
5. **Speed-dependent stability:** Dynamics change significantly with towing speed

**Problem:** A single linear model (A, B matrices) cannot capture all operating conditions.

### Solution 1: Multi-Amplitude Experiments (Recommended)

**Concept:** Run experiments at different excitation amplitudes to probe the nonlinear behavior.

```bash
# Run 3 experiments at different amplitudes
for amp in 20 50 80; do
    python3 sysid_lqr_data_collection.py \
        --experiment prbs \
        --amplitude $amp \
        --duration 150 \
        --nominal-speed 1.5 \
        --bag-name "prbs_amp${amp}"
    sleep 60  # Recovery time between experiments
done
```

**MATLAB Analysis:**
```matlab
% Load all three datasets
data_20 = load('sysid_lqr_prbs_amp20_*.mat');
data_50 = load('sysid_lqr_prbs_amp50_*.mat');
data_80 = load('sysid_lqr_prbs_amp80_*.mat');

% Identify models for each amplitude
sys_20 = ssest(iddata(...), 5);
sys_50 = ssest(iddata(...), 5);
sys_80 = ssest(iddata(...), 5);

% Compare eigenvalues
eig_20 = eig(sys_20.A);
eig_50 = eig(sys_50.A);
eig_80 = eig(sys_80.A);

% Choose model with best fit at nominal operating amplitude
% OR use weighted average of matrices
A_avg = 0.5*sys_50.A + 0.25*sys_20.A + 0.25*sys_80.A;
B_avg = 0.5*sys_50.B + 0.25*sys_20.B + 0.25*sys_80.B;
```

**Benefits:**
- Captures amplitude-dependent behavior
- More robust to nonlinearities
- Can identify where linear assumption breaks down

### Solution 2: Multi-Speed Experiments (Operating Point Variation)

**Concept:** Identify models at different towing speeds to enable gain scheduling.

```bash
# Run experiments at different towing speeds
# REQUIRES COORDINATION WITH BOAT OPERATOR

# Low speed
python3 sysid_lqr_data_collection.py \
    --experiment prbs --amplitude 50 --duration 150 \
    --nominal-speed 1.0 --bag-name "prbs_speed1p0"

# Medium speed (nominal)
python3 sysid_lqr_data_collection.py \
    --experiment prbs --amplitude 50 --duration 150 \
    --nominal-speed 1.5 --bag-name "prbs_speed1p5"

# High speed
python3 sysid_lqr_data_collection.py \
    --experiment prbs --amplitude 50 --duration 150 \
    --nominal-speed 2.0 --bag-name "prbs_speed2p0"
```

**MATLAB Gain Scheduling:**
```matlab
% Identify models at each speed
speeds = [1.0, 1.5, 2.0];
A_set = cell(1, 3);
B_set = cell(1, 3);
K_set = cell(1, 3);

for i = 1:3
    data = load(sprintf('sysid_prbs_speed%.1f_*.mat', speeds(i)));
    sys = ssest(...);
    A_set{i} = sys.A;
    B_set{i} = sys.B;
    K_set{i} = lqr(A_set{i}, B_set{i}, Q, R);
end

% In real-time: interpolate gains based on current speed
function K = get_scheduled_gain(current_speed, speeds, K_set)
    % Linear interpolation between nearest two speeds
    K = interp1(speeds, K_set, current_speed, 'linear', 'extrap');
end
```

**Benefits:**
- Accounts for speed-dependent dynamics
- Near-optimal control across operating range
- Industry standard for aerospace/marine vehicles

### Solution 3: Extended Duration with Rich Excitation

**Concept:** Use longer experiments with PRBS to get better statistical identification.

```bash
# Extended PRBS experiment (3 minutes)
python3 sysid_lqr_data_collection.py \
    --experiment prbs \
    --amplitude 50 \
    --duration 180 \
    --freq-range 0.3 4.0 \
    --nominal-speed 1.5 \
    --sample-rate 200
```

**Why it helps:**
- More data points → better parameter estimation
- Averages out measurement noise
- Captures low-frequency modes (longer duration)
- Captures high-frequency modes (wider freq range)
- Better conditioning of identification problem

**Trade-off:** Longer experiments require more boat time and fuel.

### Solution 4: Multi-Axis Sequential Excitation

**Concept:** Excite each control axis separately to better isolate coupling effects.

```bash
# Roll axis only
python3 sysid_lqr_data_collection.py \
    --experiment prbs --actuators 0 \
    --amplitude 50 --duration 120 \
    --nominal-speed 1.5 --bag-name "prbs_roll"

# Pitch axis only
python3 sysid_lqr_data_collection.py \
    --experiment prbs --actuators 1 \
    --amplitude 50 --duration 120 \
    --nominal-speed 1.5 --bag-name "prbs_pitch"

# Yaw axis only
python3 sysid_lqr_data_collection.py \
    --experiment prbs --actuators 2 \
    --amplitude 50 --duration 120 \
    --nominal-speed 1.5 --bag-name "prbs_yaw"

# All axes together (for comparison)
python3 sysid_lqr_data_collection.py \
    --experiment prbs --actuators 0 1 2 \
    --amplitude 50 --duration 150 \
    --nominal-speed 1.5 --bag-name "prbs_all"
```

**MATLAB Analysis:**
```matlab
% Compare single-axis vs. multi-axis identification
% Single-axis often gives cleaner B matrix columns
% Multi-axis captures cross-coupling better

% You can construct B matrix column-by-column from single-axis tests
B_roll = B_col_from_roll_only_test;
B_pitch = B_col_from_pitch_only_test;
B_yaw = B_col_from_yaw_only_test;
B_combined = [B_roll, B_pitch, B_yaw];
```

**Benefits:**
- Isolates input-output relationships
- Easier to identify individual control effectiveness
- Can detect cross-coupling separately
- Useful for debugging control allocation issues

### Solution 5: Advanced MATLAB Techniques

After collecting data, use advanced identification methods:

#### A. Nonlinear State-Space Models (Recommended)

```matlab
% Load data
data = load('sysid_lqr_prbs_*.mat');
controllable_states = data.states(:, 1:5);
inputs = data.inputs(:, 1:3);
dt = 1/data.sampling_rate;

exp_data = iddata(controllable_states, inputs, dt);

% Try nonlinear state-space identification
sys_nl = nlhw(exp_data, [5 3 5]);  % 5 states, 3 inputs, 5 units in hidden layer

% Or use Hammerstein-Wiener model
sys_hw = nlhw(exp_data, [5 3]);

% Extract linearized A, B at operating point
[A, B, C, D] = linmod(sys_nl);
```

#### B. Subspace Methods with Regularization

```matlab
% For ill-conditioned problems (common in marine vehicles)
opt = ssestOptions;
opt.EnforceStability = true;  % Force stable eigenvalues
opt.N4Weight = 'CVA';  % Canonical variate analysis weighting

sys = ssest(exp_data, 5, opt);
```

#### C. Multi-Model Identification

```matlab
% Identify multiple models and average
N_models = 10;
A_set = zeros(5, 5, N_models);
B_set = zeros(5, 3, N_models);

for i = 1:N_models
    % Use different subsets of data or different random initializations
    subset = exp_data(1:10:end);  % Subsample
    sys_i = ssest(subset, 5, 'InitialState', 'auto');
    A_set(:,:,i) = sys_i.A;
    B_set(:,:,i) = sys_i.B;
end

% Average (robust to local minima)
A_avg = mean(A_set, 3);
B_avg = mean(B_set, 3);

% Or use median (robust to outliers)
A_robust = median(A_set, 3);
B_robust = median(B_set, 3);
```

#### D. Validation with Cross-Validation

```matlab
% Split data: 70% training, 30% validation
N = size(exp_data.y, 1);
idx_train = 1:floor(0.7*N);
idx_val = floor(0.7*N)+1:N;

train_data = exp_data(idx_train);
val_data = exp_data(idx_val);

% Identify on training set
sys = ssest(train_data, 5);

% Validate on held-out data
figure;
compare(val_data, sys);
title('Validation Performance (Should be >50%)');

% If validation fit is much worse than training fit → overfitting
% Solution: Reduce model order or increase regularization
```

### Solution 6: Optimal Experiment Design

**Pre-compute optimal excitation signals** that maximize information content.

```matlab
% Design optimal input for parameter identification
% This requires an approximate model (can use physics-based guess)

% Approximate A, B from first principles or preliminary experiment
A_guess = [...];  
B_guess = [...];

% Design optimal PRBS spectrum
opt = prbs_design_options;
opt.FreqRange = [0.1, 5.0];
opt.Amplitude = 50;
opt.SystemModel = ss(A_guess, B_guess, eye(5), zeros(5,3));

% Generate optimized PRBS
u_optimal = optimal_prbs(opt);

% Save for use in experiment
save('optimal_input.mat', 'u_optimal');
```

Then modify the Python script to load pre-computed signals.

### Practical Recommendations for Your Vehicle

**Best practices for highly nonlinear towed vehicle:**

1. **Start with PRBS, not chirp**
   - PRBS handles nonlinearities better
   - Richer excitation spectrum

2. **Run multi-amplitude sweep**
   - Amplitudes: 20, 50, 80
   - Use 50 for nominal LQR design
   - Compare all three to assess nonlinearity

3. **Use extended duration**
   - 150-180 seconds (not 60-90)
   - More data = better model

4. **Verify model quality**
   - Training fit should be >70%
   - Validation fit should be >60%
   - If gap is large → overfitting

5. **Consider gain scheduling**
   - If operating over wide speed range
   - Identify at 3 speeds: low, nominal, high

6. **Use subspace methods in MATLAB**
   - More robust than prediction error methods
   - Handle noise better

### Expected Improvements

With these optimizations, you should see:

| Metric | Standard Approach | Optimized Approach |
|--------|------------------|-------------------|
| Model fit | 50-60% | 70-85% |
| Validation fit | 40-50% | 60-75% |
| LQR stability margin | Low | High |
| Control performance | Mediocre | Good |
| Operating range | ±10% of ID speed | ±20% or more |

### Time Investment

**Typical timeline:**

- **Quick test (standard):** 1 experiment, 60s → 1 hour total
- **Multi-amplitude (recommended):** 3 experiments, 150s each → 2-3 hours
- **Multi-speed (best):** 3 speeds × 3 amplitudes = 9 experiments → 6-8 hours
- **MATLAB analysis:** 2-4 hours per dataset

**ROI:** Better initial model saves weeks of tuning and testing!

## Troubleshooting

### "Towing speed variation too high" (CV > 0.1)
**Most common issue for towed vehicles!**
- Surface boat operator not maintaining constant speed
- Sea state too rough for steady towing
- Towing cable dynamics causing speed fluctuations
- **Solution:** Repeat experiment in calmer conditions with better speed control
- **Workaround:** Use adaptive/gain-scheduled control instead of fixed LQR

### "Timeout waiting for sensors"
- Check that ROS2 topics are publishing:
  ```bash
  ros2 topic list
  ros2 topic hz /imu
  ros2 topic hz /depth
  ros2 topic hz /dvl_velocity
  ```

### "Poor model fit (<50%)"
Possible causes:
- Amplitude too small (increase `--amplitude`)
- Duration too short (increase `--duration`)
- Sensor noise (add filtering in MATLAB script)
- Nonlinear effects (try PRBS experiment, or reduce amplitude)
- Wrong frequency range (adjust `--freq-range`)

### "System is unstable" (open-loop)
This is **expected**! ROV dynamics are often open-loop unstable. The LQR controller will stabilize the closed-loop system.

### "Closed-loop system is unstable" (after LQR design)
- Check model quality (fit should be >60%)
- Increase Q penalties on critical states
- Try different Q/R ratio
- Verify A and B matrices are reasonable

### Vehicle motion too aggressive
- Reduce `--amplitude`
- Limit frequency range (e.g., `--freq-range 0.2 2.0`)
- Excite fewer actuators: `--actuators 0 1`

## Advanced Usage

### Excite Specific Actuators Only
```bash
# Only excite actuators 0 and 1 (e.g., for surge/sway dynamics)
python3 sysid_lqr_data_collection.py --experiment chirp \
    --actuators 0 1 \
    --duration 90
```

### Custom Sampling Rate
```bash
# Reduce to 100 Hz if 200 Hz causes data issues
python3 sysid_lqr_data_collection.py --experiment chirp \
    --sample-rate 100 \
    --duration 120
```

### Save to Custom Directory
```bash
python3 sysid_lqr_data_collection.py --experiment chirp \
    --output-dir ~/my_experiments/lqr_data \
    --duration 120
```

## MATLAB Analysis Options

```matlab
% Basic usage
extract_lqr_model('sysid_lqr_chirp_20251106_123456.mat');

% Don't convert angles to radians (keep in degrees)
extract_lqr_model('data.mat', 'convert_angles', false);

% Don't detrend data (keep DC offset)
extract_lqr_model('data.mat', 'detrend_data', false);

% Try different model order
extract_lqr_model('data.mat', 'model_order', 8);

% Save to custom file
extract_lqr_model('data.mat', 'output_file', 'my_model.mat');

% Skip plots (for batch processing)
extract_lqr_model('data.mat', 'plot_results', false);
```

## Expected Results

### Good Data Quality Indicators
1. **Model fit >60%** (preferably >70%)
2. **Smooth state trajectories** (no jumps or discontinuities)
3. **Clear input-output correlation** (visible in plots)
4. **Eigenvalues consistent** with physical intuition
5. **Closed-loop poles** all have negative real parts

### Typical ROV Eigenvalues (Open-Loop)
You'll likely see:
- **Stable modes:** Damped velocity dynamics (negative real parts)
- **Unstable modes:** Attitude dynamics without PID (positive real parts)
- **Complex pairs:** Oscillatory modes (pitch/heave coupling, etc.)

This is normal! The LQR controller will move all poles to the left half-plane.

## References

- **MATLAB System Identification Toolbox:** [MathWorks Documentation](https://www.mathworks.com/help/ident/)
- **LQR Theory:** Optimal Control by Lewis & Syrmos
- **ROV Dynamics:** Fossen, "Handbook of Marine Craft Hydrodynamics and Motion Control"

## File Structure

```
controllers/
├── sysid_lqr_data_collection.py    # Data collection script
├── sysid_data/                      # Output directory (auto-created)
│   └── sysid_lqr_chirp_*.mat       # Experimental data files

analysis/
├── extract_lqr_model.m              # MATLAB analysis script
├── rov_lqr_model.mat                # Extracted A, B matrices (generated)
└── lqr_gains.mat                    # LQR gain matrix K (generated)
```

## Getting Help

If you encounter issues:
1. Check sensor topics are publishing
2. Start with small amplitude and short duration
3. Verify vehicle is responding to commands in manual mode
4. Review the generated plots in MATLAB for data quality
5. Try different experiment types (chirp vs. multisine)

## Next Steps

After obtaining A and B matrices:
1. Design LQR controller with appropriate Q and R matrices
2. Simulate in MATLAB to verify performance
3. Implement K matrix in your ROV controller
4. Start with low gains and gradually increase
5. Run closed-loop experiments to validate

---

## Changelog & Roadmap

See `docs/CHANGELOG_ROADMAP.md` for a concise changelog (burst-publish PID reliability fix) and an actionable roadmap with testing & integration timelines.
