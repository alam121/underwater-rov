# System Identification for Towed Underwater Vehicles

## Overview

This document explains the unique considerations for performing system identification and LQR controller design on **towed underwater vehicles (TUVs)** - vehicles that are pulled by a surface boat rather than self-propelled.

## Fundamental Difference from Self-Propelled ROVs

### Self-Propelled ROV (Standard)
- **6 degrees of freedom** with control authority in all axes
- Surge (forward) velocity is a **controlled state**
- Can hover, move backward, change speed independently
- Linearization around arbitrary operating points (including zero velocity)

### Towed Underwater Vehicle (Your Case)
- **5 degrees of controllable freedom** (no surge thrust)
- Surge velocity is an **exogenous input** provided by towing
- Cannot hover or reverse; forward speed set by surface boat
- Linearization around **towing speed** (non-zero operating point)

## System Dynamics Model

### State-Space Representation

For a towed vehicle, the dynamics are:

```
ẋ = A*x + B*u + E*v_surge
y = C*x + D*u
```

Where:
- **x** = [sway_vel, heave_vel, roll, pitch, yaw]ᵀ (5 controllable states)
- **u** = [roll_cmd, pitch_cmd, yaw_cmd]ᵀ (3 control inputs)
- **v_surge** = towing speed (measured exogenous input)
- **E** = disturbance matrix (surge coupling effects)

### Why Surge is Exogenous

1. **No forward thrust**: Your vehicle has control surfaces (servos) but no propeller for surge
2. **Towing provides speed**: The surface boat determines forward velocity
3. **Measured but not controlled**: DVL measures surge velocity, but you cannot command it
4. **Affects other dynamics**: Forward speed creates cross-coupling (lift, drag, side forces)

## Physics of Towed Vehicle Control

### Control Surface Effects at Speed

When towing at constant speed v_surge:

1. **Roll Command** → Roll moment + Induced side force
   - Ailerons/rudders create differential lift
   - Side force magnitude proportional to v_surge²

2. **Pitch Command** → Pitch moment + Lift/Drag change
   - Elevators create vertical force
   - Lift ∝ v_surge², drag ∝ v_surge²
   - Couples strongly to heave dynamics

3. **Yaw Command** → Yaw moment + Side force
   - Rudder deflection creates side force
   - At speed, yaw angle → persistent side force → lateral motion

### Cross-Coupling Terms

The **E*v_surge** term captures:
- **Speed-dependent stability**: Many vehicles are more stable at higher speeds
- **Lift effects**: Pitch angle + forward speed → vertical force
- **Side force**: Yaw angle + forward speed → lateral force  
- **Dynamic pressure**: All aerodynamic/hydrodynamic forces scale with v²

## Implications for System Identification

### 1. Nominal Speed is Critical

**The linearization point is the towing speed**, not zero velocity:
- Model is valid near the identification speed (e.g., 1.5 m/s ±0.3 m/s)
- Different speeds → different dynamics (gain scheduling may be needed)
- **MUST maintain constant towing speed during experiments**

### 2. Reduced State Space

Unlike 6-DOF ROVs, your model has:
- **5 states instead of 6** (no surge control)
- **3 inputs instead of 4-6** (roll, pitch, yaw commands only)
- Smaller A matrix (5×5 vs 6×6)
- Smaller B matrix (5×3 vs 6×4)

### 3. DVL Data Interpretation

When analyzing DVL velocity data:
- **surge_vel**: Towing speed (should be ~constant)
  - Check: std(surge_vel) / mean(surge_vel) < 0.1
  - If variation > 10%, data quality may be poor
- **sway_vel**: Lateral velocity (controlled state, should respond to roll/yaw)
- **heave_vel**: Vertical velocity (controlled state, should respond to pitch)

### 4. Model Assumptions

The identified model assumes:
- **Constant towing speed**: v_surge ≈ v_nominal
- **Small perturbations**: Control deflections don't significantly change speed
- **Linear regime**: Small angles, no stall or separation
- **Quasi-steady**: Towing cable dynamics ignored

## Experimental Procedure for Towed Vehicles

### Pre-Experiment Checklist

1. **Coordinate with surface boat operator:**
   - Target towing speed (e.g., 1.5 m/s)
   - Experiment duration (e.g., 120 seconds)
   - Confirm they can maintain steady speed (±5%)
   - Communication protocol established

2. **Verify sensor operation:**
   - DVL providing good velocity measurements
   - IMU healthy and calibrated
   - Depth sensor operational

3. **Set nominal speed correctly:**
   ```bash
   # --nominal-speed MUST match boat's target speed
   python3 sysid_lqr_data_collection.py --experiment chirp \
       --nominal-speed 1.5 \  # Match surface boat speed!
       --duration 120 \
       --freq-range 0.1 5.0 \
       --amplitude 50
   ```

### During Experiment

Monitor in real-time:
1. **Towing speed consistency**: Watch surge_vel from DVL
2. **Vehicle response**: Ensure control surfaces are effective
3. **Boat operator**: Confirm steady speed maintained
4. **Safety**: Adequate clearance from obstacles/sea floor

### Post-Experiment Validation

Before proceeding to MATLAB analysis, check:

```python
import scipy.io as sio
data = sio.loadmat('sysid_lqr_chirp_20251106_123456.mat')
surge_vel = data['states'][:, 5]  # Last column

mean_speed = surge_vel.mean()
std_speed = surge_vel.std()
cv = std_speed / mean_speed  # Coefficient of variation

print(f"Mean towing speed: {mean_speed:.3f} m/s")
print(f"Std dev: {std_speed:.3f} m/s")
print(f"CV: {cv:.1%}")

if cv > 0.1:
    print("⚠️  WARNING: Towing speed variation > 10%")
    print("Consider repeating experiment with better speed control")
else:
    print("✓ Towing speed consistency acceptable")
```

## MATLAB Analysis for Towed Vehicles

### Load and Separate States

```matlab
% Load data
data = load('sysid_lqr_chirp_20251106_123456.mat');

% Separate controllable states from surge (exogenous)
controllable_states = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]
surge_vel = data.states(:, 6);              % Towing speed (exogenous)

% Verify towing speed consistency
mean_tow = mean(surge_vel);
std_tow = std(surge_vel);
cv_tow = std_tow / mean_tow;

fprintf('Towing speed: %.2f ± %.2f m/s (CV = %.1f%%)\n', ...
        mean_tow, std_tow, cv_tow*100);
```

### System Identification

```matlab
% Create iddata object (5 controllable states, 3 inputs)
control_inputs = data.inputs(:, 1:3);  % [roll, pitch, yaw commands]
dt = 1 / data.sampling_rate;

exp_data = iddata(controllable_states, control_inputs, dt);
exp_data.InputName = {'roll_cmd', 'pitch_cmd', 'yaw_cmd'};
exp_data.OutputName = {'sway_vel', 'heave_vel', 'roll', 'pitch', 'yaw'};

% Estimate 5-state continuous-time model
sys_c = ssest(exp_data, 5, 'Form', 'free', 'Ts', 0);

% Extract A and B matrices
[A, B, C, D] = ssdata(sys_c);

% Check model quality
figure;
compare(exp_data, sys_c);
title('Model Validation (Should be > 60% fit)');
```

### Optional: Surge Coupling Analysis

If you want to quantify how towing speed affects the dynamics:

```matlab
% Treat surge as a measured disturbance
exp_data_dist = iddata(controllable_states, control_inputs, dt, ...
                       'MeasuredDisturbances', surge_vel);

% Estimate model with disturbance input
sys_with_surge = ssest(exp_data_dist, 5);
[A2, B2, C2, D2, K2] = ssdata(sys_with_surge);

% B2 now includes both control inputs AND surge disturbance effects
% This gives you the E matrix: B2 = [B, E]
```

## LQR Controller Design for Towed Vehicles

### State Weighting (Q Matrix)

For towed vehicles, typical priorities:

```matlab
% Q = diag([q_sway, q_heave, q_roll, q_pitch, q_yaw])

% Example 1: Attitude-priority (common for towed vehicles)
Q = diag([1, 1, 10, 10, 10]);  % Heavy penalty on attitude errors

% Example 2: Depth-priority (oceanographic missions)
Q = diag([1, 10, 5, 5, 5]);    % Heavy penalty on heave (depth control)

% Example 3: Balanced
Q = diag([5, 5, 10, 10, 10]);  % Balanced vel + attitude
```

### Control Weighting (R Matrix)

```matlab
% R = diag([r_roll, r_pitch, r_yaw])

% Conservative (gentle control)
R = diag([10, 10, 10]);

% Aggressive (faster response)
R = diag([0.1, 0.1, 0.1]);

% Asymmetric (if one axis has less authority)
R = diag([1, 1, 5]);  % Yaw is more expensive (less effective)
```

### Compute and Validate Gains

```matlab
% Compute LQR gains
K = lqr(A, B, Q, R);  % K is 3×5

% Closed-loop eigenvalues
A_cl = A - B*K;
poles = eig(A_cl);

fprintf('Closed-loop poles (all should have negative real part):\n');
disp(poles);

if all(real(poles) < 0)
    fprintf('✓ Stable closed-loop system at %.2f m/s towing speed\n', mean_tow);
else
    fprintf('⚠️  Unstable! Increase Q or decrease R and retry.\n');
end
```

## Implementation Considerations

### 1. Operating Point Dependency

**The LQR gains K are valid near the towing speed used for identification.**

If actual towing speed varies significantly:

| Speed Variation | Recommendation |
|-----------------|----------------|
| < ±10% | Use single LQR gains (acceptable) |
| ±10-20% | Monitor performance, may need adjustment |
| > ±20% | **Use gain scheduling or adaptive control** |

### 2. Control Law

```python
# Measure current state (from sensors)
x = np.array([sway_vel, heave_vel, roll, pitch, yaw])  # 5×1 vector

# Compute control command
u = -K @ x  # 3×1 vector: [roll_cmd, pitch_cmd, yaw_cmd]

# Apply control (publish to /joy topic or equivalent)
send_control_commands(u[0], u[1], u[2])  # roll, pitch, yaw
```

### 3. Gain Scheduling (Optional)

If operating over a range of speeds:

```matlab
% Identify models at multiple speeds
speeds = [1.0, 1.5, 2.0];  % m/s
K_array = cell(1, 3);

for i = 1:3
    % Load data for this speed
    data = load(sprintf('sysid_speed_%.1f.mat', speeds(i)));
    % ... identification ...
    K_array{i} = lqr(A, B, Q, R);
end

% In real-time, interpolate gains based on current speed
K_current = interp_gains(K_array, speeds, current_speed);
```

## Practical Tips

### Start Conservative
1. Begin with small Q/large R → gentle control
2. Verify stability in simulation before hardware tests
3. Gradually increase performance (larger Q, smaller R)

### Monitor Key Metrics
- **Towing speed variation**: Should remain < 10%
- **Control saturation**: Are commands hitting limits?
- **Tracking error**: How well does vehicle follow desired state?

### Common Issues

**Issue**: Controller oscillates or is unstable  
**Cause**: Gains too aggressive or model mismatch  
**Fix**: Increase R (reduce control authority) or re-identify at correct speed

**Issue**: Sluggish response  
**Cause**: Gains too conservative  
**Fix**: Increase Q (penalize errors more) or decrease R

**Issue**: Performance degrades at different speeds  
**Cause**: Operating point dependency  
**Fix**: Implement gain scheduling or adaptive control

## Summary

For towed underwater vehicles:

✅ **DO:**
- Treat surge as an exogenous input (not controlled)
- Linearize around the towing speed
- Coordinate with surface boat operator for constant speed
- Use 5-state model (exclude surge from control)
- Verify towing speed consistency (CV < 10%)
- Test LQR gains at the identification speed first

❌ **DON'T:**
- Try to control surge velocity (you have no thrust)
- Assume model is valid at arbitrary speeds (it's not)
- Ignore towing speed variation (degrades identification)
- Use 6-state model from self-propelled ROV papers
- Forget that forward speed affects lift/drag/side forces

## References

1. Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. Wiley. (Chapter on towed bodies)
2. Newman, J. N. (1977). *Marine Hydrodynamics*. MIT Press. (Towed body dynamics)
3. Prestero, T. (2001). *Verification of a Six-Degree of Freedom Simulation Model for the REMUS AUV*. MS Thesis, MIT. (Includes towed mode analysis)

---

*For questions or issues, refer to the main LQR_SYSID_README.md or consult the changelog.*
