# Nonlinear System Identification Quick Guide

## Why Your Towed Vehicle is Highly Nonlinear

### Physical Nonlinearities

1. **Hydrodynamic Drag**: F_drag = ½ρC_d A v² 
   - Quadratic in velocity
   - C_d varies with Reynolds number

2. **Lift Forces**: F_lift = ½ρC_L A v²
   - Quadratic in speed
   - C_L varies with angle of attack (can stall)

3. **Cross-Coupling**: 
   - Yaw angle → sideforce (depends on forward speed)
   - Pitch angle → vertical force (varies with speed²)

4. **Control Saturation**:
   - Servos have physical limits
   - Effectiveness decreases at large deflections

5. **Speed-Dependent Stability**:
   - Different dynamics at 1 m/s vs. 2 m/s
   - Operating point strongly affects behavior

## Best Practices for Nonlinear Identification

### ✅ DO These Things

1. **Use PRBS, not chirp**
   ```bash
   python3 sysid_lqr_data_collection.py --experiment prbs \
       --duration 150 --freq-range 0.3 4.0 --amplitude 50
   ```

2. **Run multi-amplitude sweep**
   ```bash
   cd /home/risc/code_bases/projection-tuv/code/utils/controllers
   ./run_multiamp_sysid.sh 1.5 60
   ```
   - Probes nonlinear behavior
   - Reveals where linear assumption breaks down
   - Takes ~40 minutes total

3. **Use longer duration (150-180s)**
   - More data = better statistics
   - Captures low-frequency modes
   - Averages out noise

4. **Verify towing speed consistency**
   - Check CV < 10% in experiment output
   - Poor consistency → poor model

5. **Use subspace methods in MATLAB**
   ```matlab
   opt = ssestOptions;
   opt.EnforceStability = true;
   sys = ssest(data, 5, opt);
   ```

6. **Validate with cross-validation**
   ```matlab
   train_data = data(1:floor(0.7*N));
   val_data = data(floor(0.7*N)+1:end);
   compare(val_data, sys);  % Should be >50%
   ```

### ❌ DON'T Do These Things

1. **Don't use chirp for nonlinear systems**
   - Chirp is good for linear systems only
   - PRBS is industry standard for nonlinear

2. **Don't use single amplitude**
   - Won't capture amplitude-dependent behavior
   - Model may fail outside tested range

3. **Don't use short duration (<60s)**
   - Insufficient data for reliable estimates
   - High sensitivity to noise

4. **Don't ignore validation fit**
   - Training fit >70%, validation <40% → overfitting
   - Reduce model order or add regularization

5. **Don't assume model works at all speeds**
   - Linearization is local
   - Valid ±10-20% of identification speed

## Quick Workflow

### Step 1: Run Multi-Amplitude Experiments (~40 min)

```bash
cd code/utils/controllers
./run_multiamp_sysid.sh 1.5 60
```

This runs 4 PRBS experiments at amplitudes: 20, 40, 60, 80

### Step 2: Analyze in MATLAB (~10 min)

```matlab
cd ../analysis
[models, metrics] = analyze_multiamp_data();
```

This will:
- Load all 4 datasets
- Identify model for each amplitude
- Compare eigenvalues and B-matrices
- Assess nonlinearity
- Create averaged model
- Save best model

### Step 3: Design LQR Controller (~5 min)

```matlab
load tuv_lqr_model_best.mat

Q = diag([1, 1, 10, 10, 10]);  % Prioritize attitude
R = diag([1, 1, 1]);            % Equal control cost

K = lqr(A_best, B_best, Q, R);

% Verify stability
poles = eig(A_best - B_best*K);
if all(real(poles) < 0)
    fprintf('✓ Stable controller\n');
end

save('lqr_gains_tuv.mat', 'K', 'Q', 'R', 'A_best', 'B_best');
```

### Step 4: Validate Before Hardware Test

```matlab
% Simulate closed-loop response
sys_cl = ss(A_best - B_best*K, B_best, eye(5), zeros(5,3));

% Step response
figure;
step(sys_cl);
title('Closed-Loop Step Response');

% Check settling time, overshoot, etc.
```

## Expected Results

### Model Quality

| Metric | Poor | Acceptable | Good | Excellent |
|--------|------|------------|------|-----------|
| Training fit | <50% | 50-60% | 60-70% | >70% |
| Validation fit | <40% | 40-50% | 50-60% | >60% |
| Speed CV | >15% | 10-15% | 5-10% | <5% |

### Nonlinearity Assessment

After multi-amplitude analysis:

**If eigenvalue variation < 10%:**
- System is nearly linear ✓
- Single model sufficient
- Use best-fit model

**If eigenvalue variation 10-30%:**
- Weakly nonlinear ⚠️
- Use averaged model or gain scheduling
- Monitor performance across operating range

**If eigenvalue variation > 30%:**
- Strongly nonlinear ❌
- Consider:
  1. Gain scheduling (multiple speeds)
  2. Adaptive control
  3. Nonlinear control (sliding mode, backstepping)
  4. Reduce operating range

## Advanced Techniques

### Gain Scheduling (for wide speed range)

```bash
# Identify at 3 speeds: 1.0, 1.5, 2.0 m/s
for speed in 1.0 1.5 2.0; do
    python3 sysid_lqr_data_collection.py \
        --experiment prbs --amplitude 50 --duration 150 \
        --nominal-speed $speed --bag-name "speed${speed}"
done
```

```matlab
% In MATLAB
speeds = [1.0, 1.5, 2.0];
K_set = cell(1, 3);

for i = 1:3
    % Identify and design LQR for each speed
    data = load(sprintf('speed%.1f_*.mat', speeds(i)));
    sys = ssest(...);
    K_set{i} = lqr(sys.A, sys.B, Q, R);
end

% In real-time: interpolate based on current speed
K_current = interp1(speeds, K_set, current_speed);
```

### Nonlinear State-Space Models

```matlab
% Use System Identification Toolbox nonlinear models
sys_nl = nlhw(data, [5 3 5]);  % Hammerstein-Wiener

% Extract linearized model at operating point
[A, B, C, D] = linmod(sys_nl);
```

### Robust Identification

```matlab
% Average multiple models (robust to local minima)
N_models = 10;
A_set = zeros(5, 5, N_models);

for i = 1:N_models
    subset = data(i:10:end);  % Different subsamples
    sys = ssest(subset, 5);
    A_set(:,:,i) = sys.A;
end

A_robust = median(A_set, 3);  % Median is robust to outliers
```

## Troubleshooting

### "Fit is only 45%"
- Try PRBS instead of chirp
- Increase duration (150-180s)
- Run multi-amplitude sweep
- Check towing speed consistency

### "Eigenvalues vary wildly across amplitudes"
- System is highly nonlinear
- Use gain scheduling
- Or consider nonlinear control

### "Validation fit much worse than training"
- Overfitting!
- Reduce model order (try 4 states instead of 5)
- Add regularization (opt.Regularization = 'on')
- Get more data (longer duration)

### "Model is unstable"
- Use opt.EnforceStability = true
- Check data quality (speed CV < 10%)
- Ensure sufficient excitation (PRBS amplitude)

## References

- **PRBS Design**: Godfrey, K. (1993). *Perturbation Signals for System Identification*
- **Nonlinear System ID**: Ljung, L. (1999). *System Identification: Theory for the User*
- **Marine Vehicle Dynamics**: Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics*
- **LQR for Nonlinear Systems**: Khalil, H. K. (2002). *Nonlinear Systems*

## Summary

For towed underwater vehicles:

1. **Use PRBS** (not chirp)
2. **Multi-amplitude sweep** (20, 40, 60, 80)
3. **Longer duration** (150-180s)
4. **Check speed consistency** (CV < 10%)
5. **Validate models** (train/val split)
6. **Consider gain scheduling** (if wide speed range)

**Time investment:** 1-2 hours experiments + 1 hour analysis = **better model, less tuning**

---

*Quick reference for optimizing nonlinear system identification*  
*Last updated: 2025-11-07*
