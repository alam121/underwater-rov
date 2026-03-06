#!/bin/bash
# Complete example workflow for running a system ID experiment
# This demonstrates the full process from start to finish

set -e  # Exit on error

echo "======================================================================"
echo "  COMPLETE SYSTEM ID WORKFLOW EXAMPLE"
echo "======================================================================"
echo ""
echo "This script demonstrates a complete system identification workflow."
echo "It shows all the steps but does NOT run them automatically."
echo "Copy and paste the commands you want to run."
echo ""
echo "======================================================================"

# Check if we're in the right directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f "$SCRIPT_DIR/sysid_depth_controller.py" ]]; then
    echo "Error: Please run this from the system_id directory"
    exit 1
fi

echo ""
echo "📍 Current directory: $SCRIPT_DIR"
echo ""

cat <<'EOF'

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 1: PREPARATION
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

1. Source your ROS workspace:

   source ~/rov/install/setup.bash


2. Verify that all ROS nodes are running:

   ros2 topic list

   You should see:
   - /imu
   - /depth
   - /joy (if joystick is connected)
   - /servos_input
   - /dvl_velocity (if DVL is active)


3. Check sensor data is flowing:

   ros2 topic hz /imu
   ros2 topic hz /depth

   Both should show ~50-100 Hz (or whatever your sensor rate is)
   Press Ctrl+C to stop


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 2: RUN EXPERIMENT (Choose ONE)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Option A: AUTOMATED (RECOMMENDED) - Auto bag recording
═════════════════════════════════════════════════════

# Depth controller (3 steps, ±1m, 30s each)
./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30

# Pitch controller (4 steps, ±10°, 20s each)
./run_sysid_experiment.sh pitch --steps 4 --magnitude 10 --duration 20

# Roll controller (4 steps, ±15°, 15s each)
./run_sysid_experiment.sh roll --steps 4 --magnitude 15 --duration 15


Option B: MANUAL - You control bag recording
═════════════════════════════════════════════

# Terminal 1: Start bag recording first
ros2 bag record -a -o ~/ROSBAGS/depth_sysid_$(date +%Y%m%d_%H%M%S)

# Terminal 2: Run experiment
./sysid_depth_controller.py --steps 3 --magnitude 1.0 --duration 30

# When done, press Ctrl+C in Terminal 1 to stop recording


Option C: VERBOSE - See detailed status updates
═════════════════════════════════════════════════

./run_sysid_experiment.sh depth --steps 3 --magnitude 1.0 --duration 30 --verbose


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 3: WHAT YOU'LL SEE
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

The experiment will:

1. Check for sensor data (IMU, depth, etc.)
   ⏳ Waiting for sensor data...
   ✓ All sensors active

2. Set PID gains (if auto-PID enabled)
   → Depth PID gains: P=0.5000, I=0.0500, D=0.1000

3. Enable the controller
   ✓ Depth controller ENABLED (button bit 2)

4. Move to initial setpoint
   📍 Moving to initial depth: 2.00m
   ⏳ Stabilizing for 15s...

5. Execute step responses
   ==================================================
   STEP 1 of 3
   ==================================================
   → Target: 3.00m (DOWN - deeper)
   Depth:   2.95m | Pitch:  -2.3° | Roll:   0.1°

6. Return to initial and disable
   ✓ Depth controller DISABLED (button bit 3)
   ✓ Experiment finished successfully!


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 4: ANALYZE RESULTS
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Your bag file is saved in ~/ROSBAGS/

Method A: Pitch-specific analysis (for pitch experiments)
══════════════════════════════════════════════════════════

python3 analyze_pitch_dynamics.py ~/ROSBAGS/pitch_sysid_20241104_153000

This will generate:
- pitch_overview.png (full timeline)
- step_response_N_direction.png (individual steps)
- time_constant_summary.txt (statistics)
- aligned_pitch_data.csv (raw data)


Method B: Multi-axis analysis (for any experiment)
════════════════════════════════════════════════════

# Extract and align data
python3 extract_and_align_data.py ~/ROSBAGS/depth_sysid_20241104_153000

# Run system identification
cd ~/ROSBAGS/depth_sysid_20241104_153000
python3 ~/code_bases/system_id/run_system_identification.py

This will generate:
- aligned_rov_data.csv (all data)
- roll_model_validation.png
- pitch_model_validation.png


Method C: Quick visualization
══════════════════════════════

python3 plot_pitch_vs_joystick.py ~/ROSBAGS/pitch_sysid_20241104_153000


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 5: INTERPRET RESULTS
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

From analyze_pitch_dynamics.py or run_system_identification.py:

Time Constant (τ):
------------------
- Small τ (< 1s)   → Fast, responsive system
- Medium τ (1-3s)  → Typical for ROV
- Large τ (> 5s)   → Slow, sluggish system

Typical values:
  - Roll:  0.5 - 2.0 seconds (fastest)
  - Pitch: 1.0 - 4.0 seconds (medium)
  - Depth: 2.0 - 8.0 seconds (slowest)


Steady-State Gain (K):
----------------------
- How much output you get per unit input
- Depth:      K in meters per command
- Pitch/Roll: K in degrees per command

Example: K = 15°/cmd means full joystick gives 15° pitch


Goodness of Fit (R²):
--------------------
- R² > 0.90  → Excellent fit (first-order model is good)
- R² > 0.80  → Good fit
- R² < 0.70  → Poor fit (system may be higher order)


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 6: TUNE PID CONTROLLER (Optional)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Based on the time constant you found:

PID Tuning Rules:
-----------------
- Proportional (P):  Start with 1/(2τ) to 1/τ
- Integral (I):      Start with P/(4τ) to P/(2τ)
- Derivative (D):    Start with P×τ/8 to P×τ/4

Example for τ = 2.0 seconds:
- P = 0.5 to 1.0
- I = 0.06 to 0.25
- D = 0.25 to 0.5

Edit the script to use your tuned gains:
1. Open sysid_XXX_controller.py
2. Find set_XXX_pid_gains() call
3. Update P, I, D values
4. Re-run experiment


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
STEP 7: ITERATE (Optional)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

To improve your controller:

1. Run experiment with current gains
2. Analyze results (time constant, overshoot, settling time)
3. Adjust PID gains based on response
4. Run experiment again with new gains
5. Compare results

Keep a log of your experiments:
  Experiment | P    | I    | D    | τ (s) | Overshoot | Notes
  ─────────────────────────────────────────────────────────────
  depth_01   | 0.5  | 0.05 | 0.1  | 3.2   | 5%        | Good
  depth_02   | 0.8  | 0.08 | 0.15 | 2.8   | 12%       | Too aggressive
  depth_03   | 0.6  | 0.06 | 0.12 | 3.0   | 3%        | Best so far


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
ADDITIONAL RESOURCES
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Documentation:
- SYSID_EXPERIMENTS_README.md    Complete guide
- SYSID_SUMMARY.md               Quick reference card
- PITCH_ANALYSIS_README.md       Pitch-specific analysis
- README.md                      Overall system ID tools

Helper Scripts:
- SYSID_QUICK_START.sh          Quick reference commands
- run_sysid_experiment.sh       Automated experiment runner
- inspect_bag_topics.py         View bag contents

Troubleshooting:
- Script hangs at startup     → Check sensor topics with `ros2 topic list`
- Controller not responding   → Verify button mask in `/joy/buttons_mask`
- Poor R² fit                 → System may be nonlinear or higher order
- Large overshoot             → Reduce P and I gains
- Slow response               → Increase P gain (but watch for overshoot)


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
READY TO START
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Your system identification tools are ready to use!

To get started:
1. Source ROS:   source ~/rov/install/setup.bash
2. Quick guide:  ./SYSID_QUICK_START.sh
3. Run test:     ./run_sysid_experiment.sh depth --steps 2 --magnitude 0.5

Good luck with your experiments! 🚀

EOF

echo ""
echo "======================================================================"
echo "For more information, see SYSID_EXPERIMENTS_README.md"
echo "======================================================================"
