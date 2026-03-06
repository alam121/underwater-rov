#!/bin/bash
# Automated experiment runner with ROS bag recording
# This script starts bag recording and runs a system ID experiment

# Default values
EXPERIMENT=""
BAG_DIR="$HOME/ROSBAGS"
BAG_NAME=""
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Base project directory (one level up from scripts/)
BASE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
CONTROLLERS_DIR="${BASE_DIR}/controllers"

# Capture original arguments (before any shifting) so we can build
# a descriptive tag for generated bag names that includes experiment
# parameters (e.g. pid gains, magnitude, duration, steps, verbose).
ALL_ARGS=("$@")

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        depth|pitch|roll|yaw|full)
            EXPERIMENT="$1"
            shift
            ;;
        --bag-dir)
            BAG_DIR="$2"
            shift 2
            ;;
        --bag-name)
            BAG_NAME="$2"
            shift 2
            ;;
        --help|-h)
            echo "Usage: $0 <depth|pitch|roll|yaw|full> [experiment_options] [--bag-dir DIR] [--bag-name NAME]"
            echo ""
            echo "Experiment types:"
            echo "  depth  - Depth controller only"
            echo "  pitch  - Pitch controller only"
            echo "  roll   - Roll controller only"
            echo "  yaw    - Yaw controller (step responses)"
            echo "  full   - All controllers (depth, pitch, roll) simultaneously"
            echo ""
            echo "Examples:"
            echo "  $0 depth --steps 3 --magnitude 1.0"
            echo "  $0 pitch --steps 4 --magnitude 10"
            echo "  $0 roll --steps 4 --magnitude 15 --verbose"
            echo ""
            echo "  # Full system test with all controllers"
            echo "  $0 full --depth 2.0 3.0 --depth-pid 0.5 0.05 0.1 --pitch-pid 0.8 0.02 0.15"
            echo "  $0 full --depth 3.0 --duration 60 --pitch 5.0 --verbose"
            echo "  # Yaw step-response experiment"
            echo "  $0 yaw --steps 4 --magnitude 30 --duration 15"
            echo ""
            echo "Options:"
            echo "  --bag-dir DIR    Directory for ROS bags (default: ~/ROSBAGS)"
            echo "  --bag-name NAME  Custom bag name (default: <experiment>_sysid_TIMESTAMP)"
            echo ""
            echo "All other options are passed to the experiment script."
            echo "Run './sysid_<experiment>_controller.py --help' for experiment-specific options."
            exit 0
            ;;
        *)
            break
            ;;
    esac
done

# Validate experiment type
if [[ -z "$EXPERIMENT" ]]; then
    echo -e "${RED}Error: Must specify experiment type (depth, pitch, roll, or full)${NC}"
    echo "Usage: $0 <depth|pitch|roll|full> [options]"
    echo "Run '$0 --help' for more information"
    exit 1
fi

# Generate bag name if not provided. If BAG_NAME is empty, build a
# descriptive name that includes a timestamp and key flags extracted
# from the original CLI args (captured in ALL_ARGS above).
if [[ -z "$BAG_NAME" ]]; then
    TIMESTAMP=$(date +%Y%m%d_%H%M%S)

    # Build TAGS from original args to make bag names easier to trace
    TAGS=""
    ARGS=("${ALL_ARGS[@]}")
    i=0
    while [ $i -lt ${#ARGS[@]} ]; do
        arg="${ARGS[$i]}"
        case "$arg" in
            --magnitude|--duration|--steps|--initial-depth|--initial-pitch|--initial-roll)
                # value follows the flag
                next_index=$((i+1))
                if [ $next_index -lt ${#ARGS[@]} ]; then
                    val="${ARGS[$next_index]}"
                    # shorten flag name and add tag
                    name="${arg#--}"
                    TAGS+="_${name}-${val}"
                    i=$((i+1))
                fi
                ;;
            --pid)
                # next 3 values expected
                if [ $((i+3)) -lt ${#ARGS[@]} ]; then
                    p1="${ARGS[$((i+1))]}"; p2="${ARGS[$((i+2))]}"; p3="${ARGS[$((i+3))]}"
                    TAGS+="_pid-${p1}_${p2}_${p3}"
                    i=$((i+3))
                fi
                ;;
            --depth-pid|--pitch-pid|--roll-pid)
                if [ $((i+3)) -lt ${#ARGS[@]} ]; then
                    p1="${ARGS[$((i+1))]}"; p2="${ARGS[$((i+2))]}"; p3="${ARGS[$((i+3))]}"
                    name="${arg#--}"
                    TAGS+="_${name}-${p1}_${p2}_${p3}"
                    i=$((i+3))
                fi
                ;;
            --depth|--pitch|--roll)
                # single value expected; some examples may show multiple values
                next_index=$((i+1))
                if [ $next_index -lt ${#ARGS[@]} ]; then
                    val="${ARGS[$next_index]}"
                    name="${arg#--}"
                    # replace spaces or commas
                    TAGS+="_${name}-${val}"
                    i=$((i+1))
                fi
                ;;
            --verbose)
                TAGS+="_verbose"
                ;;
            --manual-pid)
                TAGS+="_manualpid"
                ;;
            # ignore other flags or values
        esac
        i=$((i+1))
    done

    # sanitize TAGS: replace any non filename-safe chars with underscore
    TAGS=$(echo "$TAGS" | sed 's/[^a-zA-Z0-9._-]/_/g')

    if [ -n "$TAGS" ]; then
        BAG_NAME="${EXPERIMENT}_sysid_${TIMESTAMP}${TAGS}"
    else
        BAG_NAME="${EXPERIMENT}_sysid_${TIMESTAMP}"
    fi
fi

# Create bag directory if it doesn't exist
mkdir -p "$BAG_DIR"

BAG_PATH="${BAG_DIR}/${BAG_NAME}"

echo -e "${GREEN}=================================================="
echo "   AUTOMATED SYSTEM ID EXPERIMENT RUNNER"
echo -e "==================================================${NC}"
echo ""
echo "Experiment: $EXPERIMENT controller"
echo "ROS bag:    $BAG_PATH"
echo "Script:     sysid_${EXPERIMENT}_controller.py"
echo "Extra args: $@"
echo ""

# Check if ROS is sourced
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}Error: ROS2 not found. Please source your workspace:${NC}"
    echo "  source ~/rov/install/setup.bash"
    exit 1
fi

# Check if controller script exists in controllers directory
SCRIPT_PATH="${CONTROLLERS_DIR}/sysid_${EXPERIMENT}_controller.py"
if [[ ! -f "$SCRIPT_PATH" ]]; then
    echo -e "${RED}Error: Controller script not found: $SCRIPT_PATH${NC}"
    echo "Expected controller scripts in: ${CONTROLLERS_DIR}"
    exit 1
fi

# Verify sensors are publishing before starting
echo ""
echo -e "${YELLOW}Checking sensor topics...${NC}"
TOPICS_OK=true

for topic in /imu /depth; do
    if ! ros2 topic info "$topic" &> /dev/null; then
        echo -e "${RED}✗ Topic $topic not found${NC}"
        TOPICS_OK=false
    else
        echo -e "${GREEN}✓ Topic $topic active${NC}"
    fi
done

if [[ "$TOPICS_OK" == "false" ]]; then
    echo ""
    echo -e "${RED}Error: Required topics not available. Check that:${NC}"
    echo "  1. Teensy interface node is running"
    echo "  2. Sensors are connected and publishing"
    echo "  3. Network connection to Teensy is working"
    exit 1
fi

echo ""
echo -e "${GREEN}All sensors OK!${NC}"
echo ""
echo "Starting experiment..."
echo "Press Ctrl+C now to cancel."

# Start ROS bag recording in background
echo ""
echo -e "${YELLOW}Starting ROS bag recording...${NC}"
ros2 bag record -a -o "$BAG_PATH" &
BAG_PID=$!

# Give bag recording time to start
sleep 2

# Function to cleanup on exit
cleanup() {
    echo ""
    echo -e "${YELLOW}Cleaning up...${NC}"

    # Stop bag recording
    if ps -p $BAG_PID > /dev/null 2>&1; then
        echo "Stopping ROS bag recording..."
        kill $BAG_PID
        wait $BAG_PID 2>/dev/null
    fi

    echo -e "${GREEN}Bag saved to: $BAG_PATH${NC}"
    echo ""
    echo "To analyze this data, run:"
    echo "  python3 analyze_pitch_dynamics.py $BAG_PATH"
    echo "or"
    echo "  python3 extract_and_align_data.py $BAG_PATH"
}

# Set trap to cleanup on script exit
trap cleanup EXIT

# Run the experiment
echo ""
echo -e "${GREEN}Starting $EXPERIMENT controller experiment...${NC}"
echo ""

python3 "$SCRIPT_PATH" "$@"
EXPERIMENT_EXIT=$?

# Wait a moment for bag to finish writing
sleep 2

if [[ $EXPERIMENT_EXIT -eq 0 ]]; then
    echo ""
    echo -e "${GREEN}=================================================="
    echo "   EXPERIMENT COMPLETED SUCCESSFULLY"
    echo -e "==================================================${NC}"
else
    echo ""
    echo -e "${RED}=================================================="
    echo "   EXPERIMENT FAILED (exit code: $EXPERIMENT_EXIT)"
    echo -e "==================================================${NC}"
fi

exit $EXPERIMENT_EXIT
