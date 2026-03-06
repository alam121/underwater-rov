# Towed Vehicle Quick Reference

## Key Facts About Your Vehicle

🚢 **TOWED VEHICLE** - Pulled by surface boat, no surge thrust

### Control Authority
| Axis | Controllable? | How? |
|------|---------------|------|
| Surge (forward) | ❌ NO | Surface boat speed |
| Sway (lateral) | ✅ YES | Roll/yaw commands → control surfaces |
| Heave (vertical) | ✅ YES | Pitch commands → control surfaces |
| Roll | ✅ YES | Roll commands → differential control |
| Pitch | ✅ YES | Pitch commands → elevators |
| Yaw | ✅ YES | Yaw commands → rudder |

### State Space Model
```
States (x): [sway, heave, roll, pitch, yaw]ᵀ         (5 controllable)
Inputs (u): [roll_cmd, pitch_cmd, yaw_cmd]ᵀ          (3 controls)
Exogenous:  surge_vel (from towing, measured by DVL)
```

## System Identification Setup

### Critical: Surface Boat Coordination

**Before experiment:**
1. ☎️ Brief boat operator on constant speed requirement
2. 🎯 Agree on target towing speed (recommend 1.5 m/s)
3. ⏱️ Confirm experiment duration (e.g., 120 seconds)
4. 📡 Test communication protocol

**During experiment:**
- Boat must maintain speed within ±5%
- No sudden course changes
- Monitor DVL surge velocity

### Running Experiments

```bash
# Standard chirp experiment
cd code/utils/controllers
python3 sysid_lqr_data_collection.py \
    --experiment chirp \
    --duration 120 \
    --freq-range 0.1 5.0 \
    --amplitude 50 \
    --nominal-speed 1.5    # MUST match boat speed!

# Conservative test (first time)
python3 sysid_lqr_data_collection.py \
    --experiment chirp \
    --duration 60 \
    --amplitude 30 \
    --nominal-speed 1.5
```

### Post-Experiment Check

```python
# Quick validation script
import scipy.io as sio
import numpy as np

data = sio.loadmat('sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat')
surge = data['states'][:, 5]  # Towing speed

print(f"Mean speed: {surge.mean():.2f} m/s")
print(f"Std dev:    {surge.std():.3f} m/s")
print(f"CV:         {surge.std()/surge.mean():.1%}")

if surge.std()/surge.mean() > 0.1:
    print("⚠️  Speed variation too high - repeat with better boat control")
else:
    print("✓ Good data quality")
```

## MATLAB Analysis

### Quick Analysis Workflow

```matlab
% 1. Load data
data = load('sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat');

% 2. Check towing speed
surge_vel = data.states(:, 6);
fprintf('Tow speed: %.2f ± %.2f m/s\n', mean(surge_vel), std(surge_vel));

% 3. Extract controllable states (5) and inputs (3)
x = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]
u = data.inputs(:, 1:3);  % [roll_cmd, pitch_cmd, yaw_cmd]

% 4. Create iddata
dt = 1/data.sampling_rate;
exp_data = iddata(x, u, dt);

% 5. Identify model
sys = ssest(exp_data, 5);
[A, B, C, D] = ssdata(sys);

% 6. Check quality
compare(exp_data, sys);  % Should show >60% fit

% 7. Design LQR
Q = diag([1, 1, 10, 10, 10]);  % Prioritize attitude
R = diag([1, 1, 1]);            % Equal control cost
K = lqr(A, B, Q, R);

% 8. Verify stability
poles = eig(A - B*K);
if all(real(poles) < 0)
    fprintf('✓ Stable at %.2f m/s towing speed\n', mean(surge_vel));
end

% 9. Save
save('tuv_lqr_gains.mat', 'A', 'B', 'K', 'Q', 'R');
```

## LQR Implementation

### Control Law

```python
# In your ROS node
import numpy as np

# Load gains
K = np.array([...])  # 3×5 matrix from MATLAB

# Measure state
x = np.array([
    sway_vel,   # from DVL
    heave_vel,  # from DVL
    roll,       # from IMU
    pitch,      # from IMU
    yaw         # from IMU
])

# Compute control
u = -K @ x  # u = [roll_cmd, pitch_cmd, yaw_cmd]

# Send commands
send_joy_commands(roll=u[0], pitch=u[1], yaw=u[2])
```

## Operating Point Considerations

### Speed Dependency

Your LQR gains are valid near the identification speed:

| Actual Speed vs ID Speed | Status | Action |
|--------------------------|--------|--------|
| < ±10% | ✅ Good | Use nominal gains |
| ±10-20% | ⚠️ Caution | Monitor performance |
| > ±20% | ❌ Invalid | Re-identify or use gain scheduling |

### When to Re-Identify

- Operating at significantly different speed
- Performance degrades
- Vehicle configuration changes
- Different sea state/conditions

## Troubleshooting

### Poor Model Fit (<60%)

**Cause:** Inconsistent towing speed  
**Fix:** Check surge velocity CV, repeat with better boat control

### Unstable Closed-Loop

**Cause:** Gains too aggressive  
**Fix:** Increase R (e.g., R = diag([10, 10, 10]))

### Sluggish Response

**Cause:** Gains too conservative  
**Fix:** Increase Q on critical states or decrease R

### Performance Varies with Speed

**Cause:** Operating far from identification speed  
**Fix:** Implement gain scheduling for different speeds

## Safety Reminders

⚠️ **ALWAYS:**
- Coordinate with boat operator
- Monitor towing speed consistency
- Have manual override ready
- Test in open water first
- Start with conservative gains

⚠️ **NEVER:**
- Try to control surge (you can't)
- Assume gains work at any speed
- Ignore speed variation during ID
- Deploy without simulation testing

## Quick Command Reference

```bash
# Data collection
cd code/utils/controllers
python3 sysid_lqr_data_collection.py --experiment chirp \
    --nominal-speed 1.5 --duration 120

# Check data quality
python3 -c "
import scipy.io as sio
d = sio.loadmat('sysid_data/sysid_lqr_chirp_*.mat')
s = d['states'][:, 5]
print(f'Speed: {s.mean():.2f}±{s.std():.3f} m/s (CV={s.std()/s.mean():.1%})')
"

# Launch MATLAB analysis
cd code/utils/analysis
matlab -nodesktop -r "extract_lqr_model_tuv; exit"
```

## File Locations

```
code/utils/
├── controllers/
│   ├── sysid_lqr_data_collection.py    # Experiment script
│   └── sysid_data/                      # Output directory
│       └── sysid_lqr_*.mat             # Collected data
├── analysis/
│   └── (MATLAB scripts here)           # Analysis tools
└── docs/
    ├── LQR_SYSID_README.md             # Detailed guide
    ├── TOWED_VEHICLE_SYSID.md          # Theory & physics
    └── CHANGELOG_ROADMAP.md            # Recent changes
```

## Further Reading

- **Full guide:** `code/utils/docs/LQR_SYSID_README.md`
- **Theory:** `code/utils/docs/TOWED_VEHICLE_SYSID.md`
- **Changes:** `code/utils/docs/CHANGELOG_ROADMAP.md`

---

*Quick reference for towed underwater vehicle system identification and LQR control design.*
*Last updated: 2025-11-07*
