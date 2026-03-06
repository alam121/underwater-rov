#!/bin/bash
#
# Multi-Amplitude System Identification Script
# 
# This script runs multiple PRBS experiments at different amplitudes
# to better characterize nonlinear towed vehicle dynamics.
#
# Usage:
#   ./run_multiamp_sysid.sh [towing_speed] [recovery_time]
#
# Example:
#   ./run_multiamp_sysid.sh 1.5 60
#

set -e  # Exit on error

# Parse arguments
TOWING_SPEED=${1:-1.5}
RECOVERY_TIME=${2:-60}

# Experiment parameters
DURATION=150
FREQ_MIN=0.3
FREQ_MAX=4.0
SAMPLE_RATE=200
AMPLITUDES=(20 40 60 80)

echo "========================================"
echo "Multi-Amplitude System Identification"
echo "========================================"
echo "Towing speed: ${TOWING_SPEED} m/s"
echo "Recovery time: ${RECOVERY_TIME} seconds"
echo "Amplitudes: ${AMPLITUDES[@]}"
echo "Duration per experiment: ${DURATION} seconds"
echo ""
echo "⚠️  IMPORTANT:"
echo "  - Coordinate with surface boat operator"
echo "  - Boat must maintain ${TOWING_SPEED} m/s constant speed"
echo "  - Total time: ~$(( ${#AMPLITUDES[@]} * (${DURATION} + ${RECOVERY_TIME}) / 60 )) minutes"
echo ""

# Confirmation
read -p "Ready to start? (y/N): " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    echo "Aborted."
    exit 1
fi

# Run experiments
for amp in "${AMPLITUDES[@]}"; do
    echo ""
    echo "========================================"
    echo "Running experiment: Amplitude = ${amp}"
    echo "========================================"
    
    python3 sysid_lqr_data_collection.py \
        --experiment prbs \
        --amplitude ${amp} \
        --duration ${DURATION} \
        --freq-range ${FREQ_MIN} ${FREQ_MAX} \
        --sample-rate ${SAMPLE_RATE} \
        --nominal-speed ${TOWING_SPEED} \
        --bag-name "multiamp_prbs_amp${amp}"
    
    exit_code=$?
    
    if [ $exit_code -ne 0 ]; then
        echo "❌ Experiment failed! Exit code: ${exit_code}"
        echo "Stopping multi-amplitude sweep."
        exit $exit_code
    fi
    
    echo ""
    echo "✓ Experiment completed successfully"
    
    # Recovery time between experiments (except after last one)
    if [ "${amp}" != "${AMPLITUDES[-1]}" ]; then
        echo ""
        echo "Recovery period: ${RECOVERY_TIME} seconds"
        echo "  - Vehicle stabilizing"
        echo "  - Preparing for next amplitude"
        for i in $(seq ${RECOVERY_TIME} -1 1); do
            printf "\r  Time remaining: %3d seconds" $i
            sleep 1
        done
        echo ""
    fi
done

echo ""
echo "========================================"
echo "Multi-Amplitude Experiments COMPLETE"
echo "========================================"
echo ""
echo "Data files saved to: ./sysid_data/"
echo ""
echo "Next steps:"
echo "  1. Check data quality (towing speed CV < 10%)"
echo "  2. Run MATLAB analysis on all datasets"
echo "  3. Compare models from different amplitudes"
echo "  4. Use amplitude-50 model for nominal LQR design"
echo ""
echo "MATLAB example:"
echo "  cd ../analysis"
echo "  matlab -nodesktop -r \"analyze_multiamp_data; exit\""
echo ""
