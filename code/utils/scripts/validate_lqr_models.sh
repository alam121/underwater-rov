#!/bin/bash
# LQR Model Split-Sample Validation - Quick Start
#
# This script helps you run split-sample validation on your LQR experiments
# following the methodology:
#   1. Split data 80/20 (training/validation)
#   2. Identify model on training data
#   3. Simulate on validation data
#   4. Compare predicted vs measured outputs
#
# Author: ROV LQR System Identification
# Date: 2025-11-06

set -e  # Exit on error

# Colors for output
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Default paths
ROSBAGS_DIR="$HOME/ROSBAGS/lqr_sysid"
UTILS_DIR="$HOME/code_bases/projection-tuv/code/utils/analysis"

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}LQR SPLIT-SAMPLE VALIDATION${NC}"
echo -e "${BLUE}========================================${NC}"
echo ""

# Check if MATLAB is available
if ! command -v matlab &> /dev/null; then
    echo -e "${RED}ERROR: MATLAB not found!${NC}"
    echo "This validation workflow requires MATLAB."
    echo "Please ensure MATLAB is installed and in your PATH."
    exit 1
fi

echo -e "${GREEN}✓ MATLAB found${NC}"
echo ""

# Check if data directory exists
if [ ! -d "$ROSBAGS_DIR" ]; then
    echo -e "${RED}ERROR: Data directory not found: $ROSBAGS_DIR${NC}"
    echo "Please specify the correct path to your LQR experiment data."
    exit 1
fi

echo -e "${GREEN}✓ Data directory found: $ROSBAGS_DIR${NC}"

# Count .mat files
MAT_COUNT=$(find "$ROSBAGS_DIR" -name "sysid_lqr_*.mat" | wc -l)
echo -e "${GREEN}✓ Found $MAT_COUNT experiment .mat files${NC}"
echo ""

if [ "$MAT_COUNT" -eq 0 ]; then
    echo -e "${RED}ERROR: No experiment .mat files found!${NC}"
    echo "Expected to find files like: sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat"
    echo ""
    echo "Did you run the LQR data collection script?"
    echo "  cd code/surface-computer"
    echo "  pixi run python3 ../utils/controllers/sysid_lqr_data_collection.py"
    exit 1
fi

# Prompt user for action
echo -e "${YELLOW}What would you like to do?${NC}"
echo "  1) Validate a SINGLE experiment (choose file interactively)"
echo "  2) Validate ALL experiments (batch processing)"
echo "  3) Use the BEST model to design LQR controller"
echo "  4) Exit"
echo ""
read -p "Enter choice [1-4]: " choice

case $choice in
    1)
        echo ""
        echo -e "${BLUE}Available experiment files:${NC}"
        echo ""
        
        # List all .mat files with numbers
        FILES=($(find "$ROSBAGS_DIR" -name "sysid_lqr_*.mat" | sort))
        
        for i in "${!FILES[@]}"; do
            filename=$(basename "${FILES[$i]}")
            echo "  $((i+1))) $filename"
        done
        
        echo ""
        read -p "Select file number [1-$MAT_COUNT]: " file_num
        
        if [ "$file_num" -lt 1 ] || [ "$file_num" -gt "$MAT_COUNT" ]; then
            echo -e "${RED}Invalid selection!${NC}"
            exit 1
        fi
        
        SELECTED_FILE="${FILES[$((file_num-1))]}"
        echo ""
        echo -e "${GREEN}Selected: $(basename "$SELECTED_FILE")${NC}"
        echo ""
        
        # Run MATLAB validation
        echo -e "${BLUE}Running split-sample validation...${NC}"
        echo ""
        
        matlab -batch "cd('$UTILS_DIR'); validate_lqr_model_split_sample('$SELECTED_FILE');"
        
        echo ""
        echo -e "${GREEN}✓ Validation complete!${NC}"
        echo ""
        echo "Results saved to:"
        RESULT_DIR="$(dirname "$SELECTED_FILE")/$(basename "$SELECTED_FILE" .mat)_validation"
        echo "  $RESULT_DIR"
        echo ""
        echo "Review:"
        echo "  - validation_summary.txt (text report)"
        echo "  - validation_timeseries.png (time series plots)"
        echo "  - validation_scatter.png (predicted vs measured)"
        echo "  - validation_residuals.png (error analysis)"
        echo "  - model_properties.png (pole-zero, step response)"
        ;;
        
    2)
        echo ""
        echo -e "${BLUE}Running batch validation on all experiments...${NC}"
        echo "This will process $MAT_COUNT files."
        echo ""
        read -p "Continue? [y/N]: " confirm
        
        if [[ ! "$confirm" =~ ^[Yy]$ ]]; then
            echo "Cancelled."
            exit 0
        fi
        
        echo ""
        echo -e "${BLUE}Processing all experiments...${NC}"
        echo ""
        
        # Run batch MATLAB script
        matlab -batch "cd('$UTILS_DIR'); batch_validate_lqr_experiments('$ROSBAGS_DIR');"
        
        echo ""
        echo -e "${GREEN}✓ Batch validation complete!${NC}"
        echo ""
        echo "Summary saved to:"
        echo "  $ROSBAGS_DIR/batch_validation_summary.mat"
        echo ""
        echo "Best model identified and saved to:"
        echo "  $ROSBAGS_DIR/BEST_MODEL_rov_lqr_model.mat"
        echo ""
        echo "Review comparison plots:"
        echo "  $ROSBAGS_DIR/batch_comparison.png"
        echo "  $ROSBAGS_DIR/best_model_analysis.png"
        ;;
        
    3)
        BEST_MODEL="$ROSBAGS_DIR/BEST_MODEL_rov_lqr_model.mat"
        
        if [ ! -f "$BEST_MODEL" ]; then
            echo ""
            echo -e "${RED}ERROR: Best model not found!${NC}"
            echo "Expected: $BEST_MODEL"
            echo ""
            echo "Please run batch validation first (option 2)."
            exit 1
        fi
        
        echo ""
        echo -e "${BLUE}Designing LQR controller using best model...${NC}"
        echo ""
        echo -e "${YELLOW}Select tuning preset:${NC}"
        echo "  1) Conservative (smooth control, larger errors tolerated)"
        echo "  2) Balanced (good tracking, moderate effort) [RECOMMENDED]"
        echo "  3) Aggressive (tight tracking, high control effort)"
        echo ""
        read -p "Enter choice [1-3]: " tuning_choice
        
        case $tuning_choice in
            1) PRESET="conservative" ;;
            2) PRESET="balanced" ;;
            3) PRESET="aggressive" ;;
            *)
                echo -e "${RED}Invalid selection, using 'balanced'${NC}"
                PRESET="balanced"
                ;;
        esac
        
        echo ""
        echo -e "${BLUE}Running LQR controller design ($PRESET tuning)...${NC}"
        echo ""
        
        # Run LQR design
        matlab -batch "cd('$UTILS_DIR'); design_lqr_controller('$BEST_MODEL', '$PRESET');"
        
        echo ""
        echo -e "${GREEN}✓ LQR controller designed!${NC}"
        echo ""
        echo "Controller gains saved to:"
        echo "  $UTILS_DIR/lqr_controller_${PRESET}.mat"
        echo ""
        echo "Next steps:"
        echo "  1. Review the closed-loop pole locations and step response"
        echo "  2. Load the K matrix from lqr_controller_${PRESET}.mat"
        echo "  3. Implement in Python/C++ using: u = -K @ state"
        echo "  4. Test in simulation before deploying to vehicle"
        ;;
        
    4)
        echo "Exiting."
        exit 0
        ;;
        
    *)
        echo -e "${RED}Invalid choice!${NC}"
        exit 1
        ;;
esac

echo ""
echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}SESSION COMPLETE${NC}"
echo -e "${BLUE}========================================${NC}"
echo ""
echo -e "${YELLOW}Summary of validation methodology:${NC}"
echo "  • Split: 80% training / 20% validation"
echo "  • ID: N4SID subspace identification on training data"
echo "  • Validate: Simulate model on validation input"
echo "  • Metrics: NRMSE, R², RMSE, MAE, correlation"
echo ""
echo -e "${YELLOW}Quality criteria:${NC}"
echo "  • Excellent: NRMSE > 70%, R² > 0.7"
echo "  • Good: NRMSE > 50%, R² > 0.5"
echo "  • Fair: NRMSE > 30%, R² > 0.3"
echo "  • Poor: Below fair thresholds"
echo ""
echo "For questions or issues, consult:"
echo "  code/utils/analysis/validate_lqr_model_split_sample.m"
echo "  code/utils/docs/CHANGELOG_ROADMAP.md"
echo ""
