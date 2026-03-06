#!/bin/bash
# Quick examples for running full-system controller experiments
# These are common test scenarios you can run directly

# Colors for output
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}  FULL CONTROLLER EXPERIMENT EXAMPLES${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""

# Example 1: Basic validation test
echo -e "${YELLOW}Example 1: Basic Validation (default gains, single depth)${NC}"
echo "Command: ./run_sysid_experiment.sh full --depth 3.0 --duration 30"
echo ""

# Example 2: Custom PID gains
echo -e "${YELLOW}Example 2: Custom PID Gains Test${NC}"
echo "Command: ./run_sysid_experiment.sh full --depth 2.5 \\"
echo "             --depth-pid 0.6 0.06 0.12 \\"
echo "             --pitch-pid 0.9 0.03 0.18 \\"
echo "             --roll-pid 1.3 0.04 0.25 \\"
echo "             --duration 40"
echo ""

# Example 3: Multi-depth step response
echo -e "${YELLOW}Example 3: Multi-Depth Step Response${NC}"
echo "Command: ./run_sysid_experiment.sh full --depth 2.0 2.5 3.0 3.5 --duration 30"
echo ""

# Example 4: Coupled dynamics test
echo -e "${YELLOW}Example 4: Depth Hold with Climbing Attitude${NC}"
echo "Command: ./run_sysid_experiment.sh full --depth 3.0 --pitch 10.0 --duration 60"
echo ""

# Example 5: Comprehensive test
echo -e "${YELLOW}Example 5: Full System Characterization (verbose)${NC}"
echo "Command: ./run_sysid_experiment.sh full \\"
echo "             --depth 2.0 2.5 3.0 3.5 \\"
echo "             --depth-pid 0.5 0.05 0.1 \\"
echo "             --pitch-pid 0.8 0.02 0.15 \\"
echo "             --roll-pid 1.2 0.03 0.2 \\"
echo "             --duration 35 --verbose"
echo ""

# Interactive selection
echo -e "${GREEN}========================================${NC}"
echo "Would you like to run one of these examples?"
echo ""
echo "1) Basic Validation"
echo "2) Custom PID Gains"
echo "3) Multi-Depth Steps"
echo "4) Coupled Dynamics"
echo "5) Full Characterization"
echo "0) Exit"
echo ""
read -p "Enter choice (0-5): " choice

case $choice in
    1)
        echo -e "${GREEN}Running Example 1...${NC}"
        ./run_sysid_experiment.sh full --depth 3.0 --duration 30
        ;;
    2)
        echo -e "${GREEN}Running Example 2...${NC}"
        ./run_sysid_experiment.sh full --depth 2.5 \
            --depth-pid 0.6 0.06 0.12 \
            --pitch-pid 0.9 0.03 0.18 \
            --roll-pid 1.3 0.04 0.25 \
            --duration 40
        ;;
    3)
        echo -e "${GREEN}Running Example 3...${NC}"
        ./run_sysid_experiment.sh full --depth 2.0 2.5 3.0 3.5 --duration 30
        ;;
    4)
        echo -e "${GREEN}Running Example 4...${NC}"
        ./run_sysid_experiment.sh full --depth 3.0 --pitch 10.0 --duration 60
        ;;
    5)
        echo -e "${GREEN}Running Example 5...${NC}"
        ./run_sysid_experiment.sh full \
            --depth 2.0 2.5 3.0 3.5 \
            --depth-pid 0.5 0.05 0.1 \
            --pitch-pid 0.8 0.02 0.15 \
            --roll-pid 1.2 0.03 0.2 \
            --duration 35 --verbose
        ;;
    0)
        echo "Exiting..."
        exit 0
        ;;
    *)
        echo "Invalid choice"
        exit 1
        ;;
esac
