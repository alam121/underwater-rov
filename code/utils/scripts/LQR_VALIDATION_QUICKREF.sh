#!/bin/bash
# LQR Split-Sample Validation - Quick Reference
# Just the essential commands for copy-paste

cat << 'EOF'

╔═══════════════════════════════════════════════════════════════════╗
║         LQR SPLIT-SAMPLE VALIDATION - QUICK REFERENCE            ║
╚═══════════════════════════════════════════════════════════════════╝

📦 COLLECT DATA
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
cd ~/code_bases/projection-tuv/code/surface-computer

# Start bag recording
ros2 bag record -a -o ~/ROSBAGS/lqr_sysid_$(date +%Y%m%d_%H%M%S)

# Run LQR data collection (chirp input, 120s)
pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py \
    --duration 120 --min-freq 0.1 --max-freq 2.0

# This creates: sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat


🔬 VALIDATE MODELS (Choose One)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Option A: Interactive Script (Recommended)
────────────────────────────────────────────────────────────────────
cd ~/code_bases/projection-tuv/code/utils/scripts
./validate_lqr_models.sh

   → Choose option 1: Validate single experiment
   → Choose option 2: Batch validate all experiments
   → Choose option 3: Design LQR controller from best model


Option B: MATLAB Direct (Single Experiment)
────────────────────────────────────────────────────────────────────
cd ~/code_bases/projection-tuv/code/utils/analysis
matlab

>> validate_lqr_model_split_sample('~/ROSBAGS/lqr_sysid/.../sysid_lqr_chirp_20251106_175124.mat');


Option C: MATLAB Direct (Batch All Experiments)
────────────────────────────────────────────────────────────────────
cd ~/code_bases/projection-tuv/code/utils/analysis
matlab

>> batch_validate_lqr_experiments('~/ROSBAGS/lqr_sysid');

   → Processes all experiments
   → Selects best model
   → Saves to: BEST_MODEL_rov_lqr_model.mat


🎮 DESIGN LQR CONTROLLER
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
cd ~/code_bases/projection-tuv/code/utils/analysis
matlab

>> design_lqr_controller('~/ROSBAGS/lqr_sysid/BEST_MODEL_rov_lqr_model.mat', 'balanced');

Tuning presets:
  'conservative'  → Smooth control, larger errors OK
  'balanced'      → Good tracking, moderate effort [RECOMMENDED]
  'aggressive'    → Tight tracking, high effort


📊 REVIEW RESULTS
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Text summary:
────────────────────────────────────────────────────────────────────
cat ~/ROSBAGS/lqr_sysid/.../experiment_validation/validation_summary.txt


View plots:
────────────────────────────────────────────────────────────────────
eog ~/ROSBAGS/lqr_sysid/.../experiment_validation/validation_*.png

Files generated:
  • validation_timeseries.png  → Training vs validation time series
  • validation_scatter.png     → Predicted vs measured
  • validation_residuals.png   → Error analysis
  • model_properties.png       → Poles, step response, Bode


✅ VALIDATION QUALITY CRITERIA
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Excellent:  NRMSE > 70%,  R² > 0.7   ✓✓✓ Ready for control!
Good:       NRMSE > 50%,  R² > 0.5   ✓✓  Good to go
Fair:       NRMSE > 30%,  R² > 0.3   ✓   Use with caution
Poor:       NRMSE < 30%,  R² < 0.3   ✗   Not recommended


🚀 IMPLEMENT ON ROV
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Python:
────────────────────────────────────────────────────────────────────
import scipy.io
import numpy as np

# Load K matrix
data = scipy.io.loadmat('lqr_controller_balanced.mat')
K = data['K']  # Shape: (4, 6)

# Control loop
state = np.array([surge_vel, sway_vel, heave_vel, roll, pitch, yaw])
control = -K @ state
actuators = np.clip(control, -1.0, 1.0)  # Saturate


C++ (Eigen):
────────────────────────────────────────────────────────────────────
Eigen::Matrix<double, 4, 6> K;
K << k00, k01, k02, k03, k04, k05,
     k10, k11, k12, k13, k14, k15,
     k20, k21, k22, k23, k24, k25,
     k30, k31, k32, k33, k34, k35;

Eigen::Vector<double, 6> state(surge, sway, heave, roll, pitch, yaw);
Eigen::Vector<double, 4> control = -K * state;


📖 DOCUMENTATION
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Full guide:     code/utils/docs/LQR_VALIDATION_README.md
This card:      code/utils/scripts/LQR_VALIDATION_QUICKREF.sh
MATLAB scripts: code/utils/analysis/validate_lqr_model_split_sample.m
                code/utils/analysis/batch_validate_lqr_experiments.m
                code/utils/analysis/design_lqr_controller.m


🔧 TROUBLESHOOTING
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Low NRMSE?           → Better excitation, longer experiment
Unstable model?      → Expected for open-loop ROV, LQR will fix
Training ≠ Val?      → Overfitting, use lower model order
Patterns in resid?   → Model mismatch, try higher order
MATLAB rank error?   → Insufficient excitation or sensor issues


━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Last Updated: November 6, 2025
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

EOF
