# LQR System ID - Quick Reference Card

## 🚀 Complete Workflow (3 Steps)

### Step 1: Collect Data (Python - on ROV)
```bash
python3 sysid_lqr_data_collection.py --experiment chirp \
    --duration 120 --freq-range 0.1 5.0 --amplitude 50
```
**Output:** `sysid_data/sysid_lqr_chirp_TIMESTAMP.mat`

---

### Step 2: Extract Model (MATLAB - offline)
```matlab
>> cd /path/to/analysis
>> [sys_c, sys_d, A, B, C, D] = extract_lqr_model('../controllers/sysid_data/sysid_lqr_chirp_TIMESTAMP.mat');
```
**Output:** `rov_lqr_model.mat` (contains A, B matrices)

---

### Step 3: Design Controller (MATLAB - offline)
```matlab
>> [K, sys_cl, metrics] = design_lqr_controller('rov_lqr_model.mat', 'balanced');
```
**Output:** `lqr_controller_balanced.mat` (contains K gain matrix)

---

## 📊 Experiment Types

| Type | Duration | Best For | Pro | Con |
|------|----------|----------|-----|-----|
| **chirp** | 120s | First-time, complete characterization | Wide frequency coverage | Slow |
| **multisine** | 60s | Fast data collection | Parallel excitation | Complex analysis |
| **step** | 60s | Simple validation | Easy interpretation | Limited frequency info |
| **prbs** | 90s | Nonlinear systems | Broad spectrum | Random, hard to repeat |

**Recommendation:** Start with `chirp`, move to `multisine` for iterations.

---

## ⚙️ Key Parameters

### `--amplitude` (Actuator Command Magnitude)
- **Too low (< 20):** Poor SNR, bad model fit
- **Good (30-50):** Clean data, safe motion
- **Too high (> 100):** Nonlinear effects, unsafe

### `--freq-range F_MIN F_MAX` (Hz)
- **F_MIN:** Capture slow dynamics (default: 0.1 Hz)
- **F_MAX:** Below Nyquist (default: 5.0 Hz for 200 Hz sampling)

### `--nominal-speed` (m/s)
- **0.0:** Linearize around hover (simplest)
- **1.0-2.0:** Linearize for forward flight (more realistic)

---

## ✅ Data Quality Checklist

After running `extract_lqr_model.m`, check:

- [ ] **Model fit > 60%** (preferably > 70%)
- [ ] **State plots are smooth** (no discontinuities)
- [ ] **Open-loop eigenvalues** make physical sense
- [ ] **Closed-loop eigenvalues** all negative (stable)
- [ ] **Controllability rank = 6** (fully controllable)

---

## 🎛️ LQR Tuning Presets

```matlab
design_lqr_controller('rov_lqr_model.mat', PRESET)
```

| Preset | Q (state penalty) | R (input penalty) | Behavior |
|--------|-------------------|-------------------|----------|
| `'conservative'` | Low | High | Smooth, slow response |
| `'balanced'` | Medium | Medium | **Recommended start** |
| `'aggressive'` | High | Low | Fast, jerky motion |

**Custom tuning:**
```matlab
Q = diag([q_surge, q_sway, q_heave, q_roll, q_pitch, q_yaw]);
R = diag([r_act0, r_act1, r_act2, r_act3]);
K = lqr(A, B, Q, R);
```

---

## 🐛 Common Issues & Fixes

### "Poor model fit (< 50%)"
- ✅ Increase `--amplitude` (try 60-80)
- ✅ Increase `--duration` (try 180s)
- ✅ Check sensor data quality in ROS

### "System is unstable" (open-loop)
- ✅ **This is normal for ROVs!** LQR will fix it.

### "Closed-loop unstable"
- ✅ Check model fit (should be > 60%)
- ✅ Increase Q state penalties
- ✅ Try different preset (`'aggressive'`)

### "Not fully controllable"
- ✅ Increase excitation amplitude
- ✅ Excite all actuators: `--actuators 0 1 2 3`
- ✅ Longer duration experiment

### Vehicle motion too violent
- ✅ Reduce `--amplitude` (try 20-30)
- ✅ Narrow frequency range: `--freq-range 0.2 2.0`

---

## 📁 File Outputs

```
controllers/
└── sysid_data/
    └── sysid_lqr_chirp_20251106_153045.mat  ← Step 1 output

analysis/
├── rov_lqr_model.mat                        ← Step 2 output (A, B)
└── lqr_controller_balanced.mat              ← Step 3 output (K)
```

---

## 🔬 System Model

**State vector (6 states):**
```
x = [surge_vel, sway_vel, heave_vel, roll, pitch, yaw]ᵀ
```

**Input vector (4 actuators):**
```
u = [actuator_0, actuator_1, actuator_2, actuator_3]ᵀ
```

**Dynamics:**
```
ẋ = Ax + Bu
```

**Control law:**
```
u = -K(x - x_desired)
```

---

## 🛡️ Safety Protocol

**Before experiment:**
1. Disable all PID controllers? → Script does this
2. Clear area (5m radius)? → **Manual check**
3. Manual override ready? → **Test it**
4. Someone watching vehicle? → **Required**
5. Start small (amplitude 30, duration 30s)? → **Recommended**

**During experiment:**
- Monitor vehicle motion
- Ready to hit Ctrl+C
- Check for obstacles

**After experiment:**
- Script sends zero commands automatically
- Verify vehicle stopped
- Re-enable PIDs for normal operation

---

## 📞 Quick Help

**Check ROS topics are alive:**
```bash
ros2 topic list
ros2 topic hz /imu
ros2 topic hz /dvl_velocity
```

**Test actuators manually:**
```bash
ros2 topic pub /thruster_commands std_msgs/msg/Int16MultiArray "{data: [0, 0, 0, 0]}"
```

**Review experiment data:**
```matlab
data = load('sysid_lqr_chirp_TIMESTAMP.mat');
plot(data.time, data.states);
```

---

## 🎓 Theory Recap

**Why open-loop?**
- PID hides true dynamics → bad model
- We need input → output mapping
- LQR needs linearized plant model

**Why A and B matrices?**
- `A` = how states evolve naturally
- `B` = how inputs affect states
- LQR uses these to compute optimal K

**What is K matrix?**
- Feedback gain: `u = -Kx`
- Maps state errors → actuator commands
- Minimizes cost J = ∫(xᵀQx + uᵀRu)dt

---

## 📚 Full Documentation

Read: `docs/LQR_SYSID_README.md`

Changelog & Roadmap: `docs/CHANGELOG_ROADMAP.md`
