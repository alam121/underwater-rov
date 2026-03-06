# LQR System ID Workflow Diagram

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                         LQR CONTROLLER DESIGN WORKFLOW                       │
└─────────────────────────────────────────────────────────────────────────────┘

STEP 1: DATA COLLECTION (Python - On ROV)
═══════════════════════════════════════════════════════════════════════════════

┌─────────────┐       ┌──────────────────────────────────────────┐
│   Operator  │──────▶│  ./run_lqr_experiment.sh chirp           │
│   Terminal  │       │                                           │
└─────────────┘       │  OR                                       │
                      │                                           │
                      │  python3 sysid_lqr_data_collection.py    │
                      │    --experiment chirp                     │
                      │    --duration 120                         │
                      │    --freq-range 0.1 5.0                   │
                      │    --amplitude 50                         │
                      └──────────────┬────────────────────────────┘
                                     │
                                     ▼
                      ┌──────────────────────────────────────────┐
                      │  Disable ALL PID Controllers             │
                      │  (Burst publish x10 for reliability)     │
                      └──────────────┬────────────────────────────┘
                                     │
                                     ▼
                      ┌──────────────────────────────────────────┐
                      │  Generate Excitation Signals             │
                      │  • Chirp: 0.1 → 5.0 Hz sweep            │
                      │  • Multisine: Sum of 10 frequencies     │
                      │  • Step: Alternating ± amplitude        │
                      │  • PRBS: Random binary sequence         │
                      └──────────────┬────────────────────────────┘
                                     │
                                     ▼
           ┌─────────────────────────┴──────────────────────────┐
           │                                                     │
           ▼                                                     ▼
    ┌────────────┐                                      ┌────────────┐
    │  Actuators │                                      │  Sensors   │
    │  (Inputs)  │                                      │ (Outputs)  │
    └────────────┘                                      └────────────┘
           │                                                     │
           │  u = [act0, act1, act2, act3]                     │
           │      4 inputs @ 200 Hz                             │
           │                                                     │
           │                    ROV                             │
           │                  Dynamics                          │
           │               ẋ = Ax + Bu                         │
           │              (Unknown!)                            │
           │                                                     │
           └────────────────────┬────────────────────────────────┘
                                │
                                │  x = [surge, sway, heave, roll, pitch, yaw]
                                │      6 states @ 200 Hz
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Log Data to .mat File                │
                │  • time: (N,) array                   │
                │  • states: (N, 6) array               │
                │  • inputs: (N, 4) array               │
                │  • metadata: sampling_rate, etc.      │
                │                                        │
                │  File: sysid_data/                     │
                │        sysid_lqr_chirp_TIMESTAMP.mat   │
                └───────────────┬────────────────────────┘
                                │
                                │  Transfer to computer
                                │  (USB, scp, network)
                                │
                                ▼


STEP 2: MODEL EXTRACTION (MATLAB - Offline)
═══════════════════════════════════════════════════════════════════════════════

                ┌───────────────────────────────────────┐
                │  load('sysid_lqr_chirp_*.mat')        │
                │                                        │
                │  [sys_c, sys_d, A, B, C, D] =         │
                │    extract_lqr_model('data.mat');     │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Pre-process Data                      │
                │  • Convert angles: deg → rad           │
                │  • Remove DC offset (detrend)          │
                │  • Create iddata object                │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  System Identification                 │
                │  (MATLAB System ID Toolbox)            │
                │                                        │
                │  sys = ssest(data, 6);  % 6 states    │
                │                                        │
                │  Uses subspace identification to       │
                │  find best-fit state-space model       │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Extract State-Space Matrices          │
                │                                        │
                │  [A, B, C, D] = ssdata(sys);          │
                │                                        │
                │  • A: 6×6 (state dynamics)            │
                │  • B: 6×4 (input mapping)             │
                │  • C: 6×6 (output mapping)            │
                │  • D: 6×4 (feedthrough)               │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Validate Model                        │
                │  • Check controllability: rank(ctrb)   │
                │  • Verify stability: eig(A)            │
                │  • Model fit: compare(data, sys)       │
                │  • Generate plots                      │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Save Results                          │
                │                                        │
                │  save('rov_lqr_model.mat',            │
                │       'A', 'B', 'C', 'D', 'sys', ...);│
                └───────────────┬────────────────────────┘
                                │
                                ▼


STEP 3: LQR CONTROLLER DESIGN (MATLAB - Offline)
═══════════════════════════════════════════════════════════════════════════════

                ┌───────────────────────────────────────┐
                │  load('rov_lqr_model.mat');           │
                │                                        │
                │  [K, sys_cl, metrics] =               │
                │    design_lqr_controller(...);        │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Define Cost Matrices                  │
                │                                        │
                │  Q = diag([q1, q2, q3, q4, q5, q6])   │
                │      State penalty (larger = more      │
                │      important to keep small)          │
                │                                        │
                │  R = diag([r1, r2, r3, r4])           │
                │      Input penalty (larger = less      │
                │      aggressive control)               │
                │                                        │
                │  Presets:                              │
                │  • Conservative: Q low, R high         │
                │  • Balanced: Q=R=1 (recommended)       │
                │  • Aggressive: Q high, R low           │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Solve Algebraic Riccati Equation      │
                │                                        │
                │  K = lqr(A, B, Q, R);                 │
                │                                        │
                │  Finds optimal gain matrix K that      │
                │  minimizes cost function:              │
                │    J = ∫(xᵀQx + uᵀRu) dt             │
                │                                        │
                │  Result: K is 4×6 matrix              │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Verify Closed-Loop Stability          │
                │                                        │
                │  A_cl = A - B*K                       │
                │  eig_cl = eig(A_cl)                   │
                │                                        │
                │  ✓ All real parts < 0 → STABLE        │
                │  ✗ Any real part > 0 → UNSTABLE       │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Analyze Performance                   │
                │  • Settling time                       │
                │  • Damping ratios                      │
                │  • Step response                       │
                │  • Pole locations                      │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Generate Implementation Code          │
                │                                        │
                │  Outputs Python/C++ code with K:       │
                │                                        │
                │  K = np.array([                       │
                │      [k11, k12, k13, k14, k15, k16],  │
                │      [k21, k22, k23, k24, k25, k26],  │
                │      [k31, k32, k33, k34, k35, k36],  │
                │      [k41, k42, k43, k44, k45, k46]   │
                │  ])                                    │
                │                                        │
                │  control = -K @ state                  │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Save Controller                       │
                │                                        │
                │  save('lqr_controller.mat',           │
                │       'K', 'Q', 'R', 'sys_cl', ...);  │
                └───────────────────────────────────────┘


STEP 4: IMPLEMENTATION (Python/C++ - On ROV)
═══════════════════════════════════════════════════════════════════════════════

                ┌───────────────────────────────────────┐
                │  Create ROS2 LQR Controller Node      │
                │                                        │
                │  class LQRController(Node):           │
                │      def __init__(self):              │
                │          self.K = <paste from MATLAB> │
                └───────────────┬────────────────────────┘
                                │
                                ▼
                ┌───────────────────────────────────────┐
                │  Control Loop (e.g., 200 Hz)           │
                │                                        │
                │  while True:                           │
                │      # 1. Measure state                │
                │      state = get_state_vector()        │
                │         = [surge, sway, heave,         │
                │            roll, pitch, yaw]           │
                │                                        │
                │      # 2. Compute control              │
                │      error = state - state_desired     │
                │      control = -K @ error              │
                │                                        │
                │      # 3. Saturate                     │
                │      control = clip(control, -200, 200)│
                │                                        │
                │      # 4. Send to actuators            │
                │      send_actuator_commands(control)   │
                └────────────────────────────────────────┘


KEY EQUATIONS & RELATIONSHIPS
═══════════════════════════════════════════════════════════════════════════════

State-Space Model:
    ẋ = Ax + Bu
    y = Cx + Du

    where:
    • x ∈ ℝ⁶ (states: surge, sway, heave, roll, pitch, yaw)
    • u ∈ ℝ⁴ (inputs: actuator commands)
    • A ∈ ℝ⁶ˣ⁶ (state dynamics matrix)
    • B ∈ ℝ⁶ˣ⁴ (input matrix)

LQR Cost Function:
    J = ∫₀^∞ (xᵀQx + uᵀRu) dt

    Minimize: state error (xᵀQx) and control effort (uᵀRu)

LQR Solution:
    K = R⁻¹BᵀP

    where P solves the Algebraic Riccati Equation:
    AᵀP + PA - PBR⁻¹BᵀP + Q = 0

Control Law:
    u = -K(x - x_desired)

    Maps state error to optimal actuator commands

Closed-Loop Dynamics:
    ẋ = (A - BK)x
    
    Eigenvalues of (A - BK) determine:
    • Stability (all real parts < 0)
    • Response speed (magnitude)
    • Oscillation (imaginary parts)


DATA FLOW SUMMARY
═══════════════════════════════════════════════════════════════════════════════

ROV Experiment  →  .mat File  →  MATLAB ssest()  →  A, B Matrices
                                                          ↓
                                                    MATLAB lqr()
                                                          ↓
                                                      K Matrix
                                                          ↓
                                                   ROV Controller
                                                          ↓
                                                  Optimal Control!


TUNING GUIDE
═══════════════════════════════════════════════════════════════════════════════

Q Matrix (State Penalty):
    Q = diag([q_surge, q_sway, q_heave, q_roll, q_pitch, q_yaw])
    
    • Larger value = more important to regulate that state
    • Typical: velocities 10-50, angles 1-10
    • Example: [10, 10, 10, 1, 1, 1] → prioritize velocities

R Matrix (Input Penalty):
    R = diag([r_act0, r_act1, r_act2, r_act3])
    
    • Larger value = penalize that actuator more (less aggressive)
    • Typical: 0.1-10
    • Example: [1, 1, 1, 1] → equal weight on all actuators

Q/R Ratio:
    • Q >> R: Tight regulation, high control effort
    • Q ≈ R: Balanced (recommended starting point)
    • Q << R: Loose regulation, smooth control


TROUBLESHOOTING FLOWCHART
═══════════════════════════════════════════════════════════════════════════════

Poor Model Fit?
    ├─ Increase amplitude
    ├─ Increase duration
    ├─ Try different experiment type
    └─ Check sensor quality

Not Controllable?
    ├─ Excite all actuators
    ├─ Increase excitation amplitude
    └─ Check actuator mapping

Closed-Loop Unstable?
    ├─ Increase Q (state penalties)
    ├─ Verify model fit > 60%
    ├─ Check eigenvalues of A
    └─ Try different Q/R ratio

Vehicle Too Aggressive?
    ├─ Increase R (input penalties)
    ├─ Reduce Q (state penalties)
    └─ Add actuator saturation

Tracking Poor?
    ├─ Increase Q for critical states
    ├─ Verify state measurements accurate
    └─ Check for model mismatch
```

---

## Quick Command Reference

```bash
# STEP 1: Collect data
./run_lqr_experiment.sh chirp

# Alternative: direct Python
python3 sysid_lqr_data_collection.py --experiment chirp --duration 120
```

```matlab
% STEP 2: Extract model
[sys_c, sys_d, A, B, C, D] = extract_lqr_model('sysid_lqr_chirp_TIMESTAMP.mat');

% STEP 3: Design controller
[K, sys_cl, metrics] = design_lqr_controller('rov_lqr_model.mat', 'balanced');
```

```python
# STEP 4: Implement on ROV
state = np.array([surge, sway, heave, roll, pitch, yaw])
control = -K @ state  # u = -Kx
send_actuator_commands(control)
```
