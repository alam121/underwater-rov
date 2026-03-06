# Changelog & Roadmap

## Changelog (summary)

- **2025-11-12** — Extended Kalman Filter (EKF) state estimation implementation:
  - **Major advancement**: Implemented full EKF-based state estimation for robust sensor fusion
  - **Problem**: Raw sensor data (IMU, DVL, depth) contains noise and biases that degrade controller performance
  - **Solution**: Added robot_localization EKF to fuse IMU orientation/accelerations, DVL velocities, and depth measurements
  - Files updated:
    - `batman_launch/package.xml` — Added robot_localization dependency
    - `batman_launch/config/ekf.yaml` — NEW comprehensive EKF configuration for underwater vehicle state estimation
    - `batman_launch/launch/ekf.launch.py` — NEW launch file for EKF node with proper parameter loading
    - `batman_launch/launch/all.launch.py` — Integrated EKF launch into main system launch
  - Key features implemented:
    - IMU fusion: orientation (roll/pitch/yaw) and angular velocities from IMU
    - DVL fusion: body-frame linear velocities (x, y) from DVL sensor
    - Depth fusion: absolute z-position from pressure sensor
    - Proper underwater vehicle kinematics with tuned process noise
    - 30Hz output rate with configurable sensor timeouts
    - TF publishing for odom→base_link transform
  - Sensor configuration:
    - IMU (/imu): provides absolute orientation and angular rates
    - DVL (/dvl_velocity): provides relative velocity measurements
    - Depth (/depth): provides absolute z-position
  - Why this matters:
    - Eliminates sensor noise and biases for cleaner controller inputs
    - Provides consistent state estimates across the entire system
    - Enables more sophisticated control strategies (LQR, MPC)
    - Foundation for advanced features like gain scheduling and trajectory tracking
    - Critical for high-performance autonomous operations
  - Usage: EKF runs automatically with `ros2 launch batman_launch all.launch.py`, publishes `/odometry/filtered` and `/tf`

- **2025-11-12** — Teensy ground truth PID status propagation:
  - **Major reliability improvement**: Updated all controller scripts to use Teensy as authoritative source for PID status instead of burst publishing
  - **Problem**: Controllers were sending unnecessary burst commands even when PIDs were already in desired state, causing network congestion and unreliable state tracking
  - **Solution**: Implemented unified pattern using /pid_status topic from Teensy with state checking and confirmation waiting
  - Files updated:
    - `controllers/sysid_roll_controller.py` — Added PIDStatus subscription, state checking in enable/disable methods, confirmation waiting, status display
    - `controllers/sysid_yaw_controller.py` — Added PIDStatus subscription, state checking in enable/disable methods, confirmation waiting, status display
    - `controllers/sysid_full_controller.py` — Added PIDStatus subscription, state checking in enable/disable methods, confirmation waiting, status display
    - `controllers/coordinated_turn_test.py` — Added PIDStatus subscription, state checking in enable/disable methods, confirmation waiting, status display
    - `controllers/sysid_lqr_data_collection.py` — Added PIDStatus subscription, state checking in disable_all_pids method, confirmation waiting
  - Key changes:
    - All controllers now subscribe to /pid_status topic from Teensy
    - Enable/disable methods check current state before sending commands
    - Controllers wait for Teensy confirmation after sending commands
    - PID status displayed in real-time output (ON/OFF/UNK indicators)
    - Burst publishing still used for reliability but only when needed
  - Why this matters:
    - Eliminates redundant network traffic during experiments
    - Provides reliable PID state tracking across all controllers
    - Prevents command conflicts and improves experiment reliability
    - Unified behavior across all controller scripts
    - Better debugging with real-time PID status indicators

- **2025-11-10** — Copilot instructions updated for strict pixi segregation:
  - **Issue**: Copilot instructions had contradictory guidance about pixi usage
  - **Problem**: Instructions said "for now, Pixi is only used in firmware" but then said "Always invoke tooling through pixi run"
  - **Solution**: Made instructions strictly clear about workspace segregation
  - Files updated:
    - `.github/copilot-instructions.md` — Added strict ❌/✅ warnings, clarified environment management, updated build workflows, specified Python execution rules
  - Key changes:
    - **Surface Computer**: Use `colcon build` directly, run Python with system/ROS Python (no pixi)
    - **Firmware**: Use `pixi run` for all commands
    - Removed contradictory language about "always use pixi"
  - Why this matters:
    - Prevents confusion about which environment management tool to use
    - Ensures correct dependency resolution in each workspace
    - Maintains separation between ROS 2 (colcon) and embedded (pixi) development
  - **Issue**: DVL widget incorrectly displayed IMU angular velocities alongside DVL data
  - **Problem**: Angular velocities (wx, wy, wz) are IMU measurements, not DVL measurements
  - **Solution**: Removed angular velocity display from DVL widget to maintain sensor separation
  - Files updated:
    - `rviz_aerial_plugins/include/rviz_aerial_plugins/displays/flight_info/dvl_widget.hpp` — Removed setAngularVelocity method declaration, wx_/wy_/wz_ member variables and labels
    - `rviz_aerial_plugins/src/rviz_aerial_plugins/displays/flight_info/dvl_widget.cpp` — Removed angular velocity UI elements, setAngularVelocity method, angular velocity updates in updateDisplay(), adjusted widget size
    - `rviz_aerial_plugins/src/rviz_aerial_plugins/displays/flight_info/flight_info_panel.cpp` — Removed call to setAngularVelocity in DVL velocity subscription callback
  - Key changes:
    - DVL widget now only displays DVL-specific data: linear velocities, altitude, status, and dead reckoning position/orientation
    - Angular velocities removed from display to avoid confusion between IMU and DVL sensors
    - Widget height reduced from 200px to 150px
  - Why this matters:
    - Maintains clear separation between different sensor types
    - Prevents user confusion about data sources
    - DVL should only show water-relative velocity measurements

- **2025-11-09** — LQR underwater dynamics capture enhancement:
  - **Major improvement**: Modified LQR data collection to capture true underwater vehicle dynamics instead of surface conditions
  - **Problem**: Previous LQR experiments started immediately at surface, missing depth-dependent hydrodynamic effects
  - **Solution**: Added automatic dive phase with stability monitoring before open-loop excitation
  - Files updated:
    - `controllers/sysid_lqr_data_collection.py` — Added dive_to_depth() and wait_for_stability() methods, modified run_experiment() to include underwater dive phase, added CLI arguments for dive parameters (--dive-depth, --dive-timeout, --stability-timeout), updated help text and examples
    - `docs/SYSID_EXPERIMENTS_README.md` — Added comprehensive LQR script documentation with underwater testing procedures, safety notes, and data quality checks
  - Key features added:
    - Automatic depth dive using depth PID controller
    - Stability monitoring (depth within 5cm, towing speed within 0.1 m/s)
    - Configurable dive depth (default 2.0m, set to 0 for surface testing)
    - Timeout protection for dive and stability phases
    - Enhanced safety documentation for underwater open-loop operation
  - Why this matters:
    - Underwater dynamics differ significantly from surface (added mass, drag, buoyancy effects)
    - LQR models trained on surface data perform poorly underwater
    - Vehicle stability requires depth and towing speed stabilization before excitation
    - Open-loop operation at depth requires careful coordination with surface boat
  - Usage: `pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py --experiment chirp --dive-depth 2.0 --nominal-speed 1.5`

- **2025-11-07** — Nonlinear system identification optimization:
  - **Major enhancement**: Added comprehensive support for highly nonlinear towed vehicle dynamics
  - Files updated:
    - `docs/LQR_SYSID_README.md` — Added extensive section "Optimizing Identification for Highly Nonlinear Systems" with 6 solution strategies
    - `controllers/sysid_lqr_data_collection.py` — Improved PRBS generation using max_len_seq for better spectral properties, added data quality metrics reporting (towing speed CV)
    - `controllers/run_multiamp_sysid.sh` — NEW automated script for multi-amplitude experiments (20, 40, 60, 80 amplitude sweep)
    - `analysis/analyze_multiamp_data.m` — NEW MATLAB function for comparing models across amplitudes, assessing nonlinearity, creating averaged models
  - Key techniques added:
    1. Multi-amplitude experiments (probe nonlinear behavior)
    2. Multi-speed experiments (gain scheduling across towing speeds)
    3. Extended duration PRBS (150-180s for better statistics)
    4. Multi-axis sequential excitation (isolate coupling effects)
    5. Advanced MATLAB methods (nonlinear SS models, subspace with regularization, multi-model averaging)
    6. Optimal experiment design (information-theoretic approach)
  - Why this matters:
    - Towed vehicles are HIGHLY nonlinear (drag ∝ v², lift varies with angle/speed, cross-coupling)
    - Single linear model insufficient for wide operating range
    - Multi-amplitude reveals where linear assumption breaks down
    - Typical improvement: 50-60% fit → 70-85% fit
  - Recommendations for users:
    - Use PRBS instead of chirp for nonlinear systems
    - Run multi-amplitude sweep (3-4 amplitudes)
    - Use 150-180s duration (not 60-90s)
    - Consider gain scheduling if operating over wide speed range

- **2025-11-07** — Towed vehicle system identification updates:
  - **Critical correction**: Updated LQR sysid to reflect towed vehicle dynamics (no surge thrust)
  - Files updated:
    - `controllers/sysid_lqr_data_collection.py` — Changed state vector from 6 to 5 controllable states (excluded surge), updated documentation to emphasize towing speed as exogenous input, changed default nominal speed to 1.5 m/s, added towing speed monitoring in output
    - `docs/LQR_SYSID_README.md` — Complete rewrite for towed vehicle: 5-state model, emphasis on constant towing speed requirement, coordination with surface boat, surge coupling analysis
    - `docs/TOWED_VEHICLE_SYSID.md` — New comprehensive guide explaining towed vehicle physics, cross-coupling effects, operating point dependency, and gain scheduling considerations
  - Key insights:
    - Surge velocity is measured but NOT controlled (surface boat determines speed)
    - Model linearized around towing speed (not zero velocity)
    - Towing speed consistency critical: coefficient of variation should be < 10%
    - LQR gains are operating-point dependent (valid near identification speed ±10-20%)
    - Forward speed creates cross-coupling: yaw→sideforce, pitch→lift, etc.

- **2025-11-06** — Burst-publish reliability fix added:
  - Motivation: intermittent UDP/ROS packet loss caused single PID enable/disable publishes to be lost during critical open-loop experiments.
  - Fix: added a helper that publishes the button-mask messages in a short burst (default: 5 Hz for 2s, 10 messages). This is used when disabling/enabling PIDs and when scripts call safety-related commands.
  - Files updated to include/use burst publish:
    - `controllers/sysid_pitch_controller.py`
    - `controllers/sysid_depth_controller.py`
    - `controllers/sysid_roll_controller.py`
    - `controllers/sysid_yaw_controller.py`
    - `controllers/sysid_lqr_data_collection.py` (uses burst disable before experiments)

- **2025-11-09** — PID stability fix for system identification experiments:
  - **Critical safety improvement**: Fixed PID control during experiments to maintain vehicle stability
  - **Problem**: All PIDs were disabled during experiments, causing vehicle instability
  - **Solution**: Keep roll PID enabled during depth/pitch/yaw experiments for stability, disable only the controller being tested
  - Files updated:
    - `controllers/sysid_depth_controller.py` — Added roll PID enable/disable methods, keeps roll PID enabled during depth experiments
    - `controllers/sysid_pitch_controller.py` — Added roll PID enable/disable methods, keeps roll PID enabled during pitch experiments  
    - `controllers/sysid_yaw_controller.py` — Added roll PID enable/disable methods, keeps roll PID enabled during yaw experiments
    - `controllers/sysid_roll_controller.py` — Roll PID correctly disabled (this is the controller being tested)
  - **PID behavior now**:
    - Depth experiments: Disable depth PID, enable roll PID (for stability)
    - Pitch experiments: Disable pitch PID, enable roll PID (for stability)
    - Yaw experiments: Disable yaw PID, enable roll PID (for stability)
    - Roll experiments: Disable roll PID (being tested, no other PIDs needed)
  - **Safety impact**: Vehicle remains upright and stable during all experiments except roll testing

- **2025-11-06** — LQR system-identification package added:
  - `controllers/sysid_lqr_data_collection.py` — main experiment script (chirp, multisine, step, PRBS)
  - `controllers/run_lqr_experiment.sh` — wrapper with quick/full presets and safety checks
  - `analysis/extract_lqr_model.m` — MATLAB model extraction pipeline
  - `analysis/design_lqr_controller.m` — MATLAB LQR design & presets
  - `docs/*` — README, quick-ref, workflow diagram, and summary

## Roadmap (recommended next steps)

1. Hardware verification (0.5–2 days)
   - Run the `quick` preset: `./run_lqr_experiment.sh quick`.
   - Confirm `.mat` files are saved to `controllers/sysid_data/` and that PIDs are reliably disabled (observe vehicle behavior, check button-mask publishes were repeated).

2. MATLAB validation (1–3 days)
   - Run `extract_lqr_model.m` on the collected data.
   - Verify model fit (>60%), controllability, and that A/B matrices look physically reasonable.

3. LQR tuning & simulation (1–3 days)
   - Use `design_lqr_controller.m` presets and simulate closed-loop responses.
   - Pick a conservative preset for initial hardware validation.

4. Controller integration & safety tests (2–5 days)
   - Implement a ROS2 LQR controller node using the generated `K` matrix.
   - Test in simulation, then on hardware with low gains and clear abort procedures.

5. Test automation & CI (ongoing)
   - Add unit tests for signal generation functions and a small integration test to assert burst-publish sends N messages.
   - Add a smoke test that parses sample `.mat` output and verifies expected fields.

6. Documentation & handover (ongoing)
   - Finalize docs, add a short `CHANGELOG.md` entry to project root if desired.
   - Record a short runbook for field operators describing the quick checklist and emergency procedures.

## Notes & Assumptions

- Timelines above assume immediate access to vehicle and MATLAB. If MATLAB license or vehicle access is delayed, expect roadmap stretch.
- The burst parameters (rate/duration) are conservative; they can be tuned later based on network performance.
- The LQR pipeline assumes the system is reasonably linear in the operating region chosen (e.g., hover or nominal forward speed).

---

If you'd like, I can also:
- Add a single-line changelog entry to the repo root `CHANGELOG.md`.
- Create a short runbook (`docs/RUNBOOK.md`) with exact pre-flight/abort steps for field operators.
- Add a small unit test that verifies the burst helper publishes at least N messages (simulated or via ros2 topic echo). Please tell me which of these you'd like next.

## Observations & Recent Changes (2025-11-06)

The assistant reviewed the repository on 2025-11-06 and recorded runtime/architecture notes plus recent yaw-control feature additions. These operational observations and UI/firmware integration notes live here so tools and contributors can consult a single authoritative source.

- The system runs a three-axis control architecture on the vehicle: Depth, Pitch and Roll PIDs are implemented and tunable at runtime via network/ROS packets.
- Depth control is implemented as a cascaded controller: Depth PID produces a pitch command which becomes the Pitch PID setpoint (cascaded Depth -> Pitch -> Servos). The Depth PID output is constrained to produce pitch angles within allowed limits.
- The firmware `ActuatorManager` centralizes PID handling, maps joystick inputs and PID outputs through a control-effectiveness matrix into four servo PWM commands, and enforces neutral/safety commands.
- A control-effectiveness / servo sign matrix exists in firmware to map roll/pitch/yaw commands into servo deflections; this is the single place to change servo sign conventions.

Recent: Yaw PID & UI integration (2025-11-05 .. 2025-11-06)
- A full yaw PID control path was implemented end-to-end (firmware ↔ ROS ↔ RViz UI):
   - Firmware: Added yaw PID gains, setpoint handling, and `applyPIDPacket`/`applySetpoint` handling for yaw in `ActuatorManager`.
   - Packet IDs: `PID_ID_YAW = 0x04`, `SETPOINT_ID_YAW = 0x13` (see `packet/include/batman/packet.h`).
   - ROS topics: `/yaw_pid_values` (std_msgs/Float32MultiArray) and `/set_yaw` (std_msgs/Float32) are used to publish gains and setpoints from surface computer to Teensy via `batman_interface`.
   - Joystick button bits: `BUTTON_YAW_ENABLE` = bit 6, `BUTTON_YAW_DISABLE` = bit 7 are used to enable/disable yaw PID.
   - RViz UI: `rviz_aerial_plugins` VehicleInformationWidget was extended to add Yaw PID inputs, Desired Yaw controls, file persistence (`values/pid_values_yaw_history.txt`, `values/pid_values_yaw_latest.txt`, `values/desired_yaw_history.txt`, `values/desired_yaw_latest.txt`), and UI status indicators.
   - Python utilities: `code/utils/controllers/sysid_yaw_controller.py` and `coordinated_turn_test.py` were added to automate system identification and coordinated-turn testing for yaw.
   - Default yaw PID starting gains in the UI and firmware: (e.g. P~0.8, I~0.02, D~0.15 in UI; firmware defaults kept conservative).

Notes and best practices for the yaw feature:
- Use the existing `pixi` tasks to build and test. Example:
   - Build rviz plugin: From `code/surface-computer` run `pixi run build --packages-select rviz_aerial_plugins`.
   - Build everything: `pixi run build` and source `install/local_setup.bash` before launching nodes.
- When debugging yaw activation/state, prefer the authoritative joystick mask publisher `joy/buttons_mask` (published by `batman_interface`) — the FlightInfoDisplay listens to that topic and mirrors enable/disable presses into the RViz UI.
- To confirm PID forwarding, watch `batman_interface` logs for messages like "Forwarding Yaw PID to Teensy - P: ..."; verify Teensy log/serial monitor shows PID application.

These observations are intended to guide future edits (for example: adding yaw PID refinements, velocity controllers, MIMO system identification, EKF-based state estimation, or experiment automation). Please update this section when the architecture changes or after major coding sessions.
