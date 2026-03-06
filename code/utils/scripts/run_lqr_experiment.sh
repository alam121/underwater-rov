#!/bin/bash
# LQR System ID Experiment Runner
# Wrapper script for easy execution of LQR data collection experiments

set -e  # Exit on error

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXPERIMENT_SCRIPT="${SCRIPT_DIR}/../controllers/sysid_lqr_data_collection.py"
DATA_DIR="$HOME/ROSBAGS/lqr_sysid"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

print_header() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  LQR SYSTEM ID EXPERIMENT RUNNER${NC}"
    echo -e "${BLUE}========================================${NC}"
    echo ""
}

print_usage() {
    cat << EOF
Usage: $0 [EXPERIMENT_TYPE] [OPTIONS]

Experiment Types:
  chirp       - Swept-frequency sine wave (recommended, 120s)
  multisine   - Multiple sine waves (fast, 60s)
  step        - Step inputs (simple, 60s)
  prbs        - Pseudo-random binary (advanced, 90s)
  quick       - Fast chirp test (30s, low amplitude)
  full        - Complete chirp (180s, standard amplitude)

Options:
  --amplitude N     Set excitation amplitude (default: 50)
  --duration N      Set experiment duration in seconds
  --freq-min N      Set minimum frequency in Hz (default: 0.1)
  --freq-max N      Set maximum frequency in Hz (default: 5.0)
  --nominal-speed N Set forward speed for linearization (default: 0)
  --actuators N...  Specify which actuators to excite (0-3, default: all)

Examples:
  $0 chirp                    # Standard chirp experiment
  $0 quick                    # Quick 30s test
  $0 full                     # Extended 3-minute experiment
  $0 multisine --amplitude 60 # Multisine with higher amplitude
  $0 chirp --nominal-speed 1.0 --duration 150

Safety:
  - Experiment runs in OPEN-LOOP (PIDs disabled)
  - Ensure clear space around vehicle
  - Have manual override ready
  - Monitor vehicle throughout experiment

EOF
}

run_safety_check() {
    echo -e "${YELLOW}⚠️  SAFETY CHECKLIST:${NC}"
    echo ""
    echo "This experiment will:"
    echo "  1. DISABLE all PID controllers (open-loop mode)"
    echo "  2. Send excitation signals to actuators"
    echo "  3. Record high-rate sensor data"
    echo ""
    echo "Before proceeding, verify:"
    echo "  [⬜] Vehicle is in open water / large test tank"
    echo "  [⬜] No obstacles within 5+ meters"
    echo "  [⬜] Manual override is tested and ready"
    echo "  [⬜] Someone is monitoring the vehicle"
    echo "  [⬜] Battery level is adequate (>50%)"
    echo "  [⬜] Communication link is stable"
    echo ""
    
    read -p "Continue with experiment? (yes/no): " confirm
    if [[ ! "$confirm" =~ ^[Yy][Ee][Ss]$ ]]; then
        echo -e "${RED}Experiment cancelled.${NC}"
        exit 0
    fi
}

check_ros() {
    echo -e "${BLUE}Checking ROS2 environment...${NC}"
    
    if ! command -v ros2 &> /dev/null; then
        echo -e "${RED}ERROR: ros2 command not found!${NC}"
        echo "Please source your ROS2 workspace first:"
        echo "  source /opt/ros/humble/setup.bash"
        exit 1
    fi
    
    # Check critical topics
    echo "Checking critical topics..."
    
    if ! ros2 topic list | grep -q "/imu"; then
        echo -e "${YELLOW}WARNING: /imu topic not found${NC}"
    else
        echo -e "${GREEN}✓${NC} /imu topic found"
    fi
    
    if ! ros2 topic list | grep -q "/depth"; then
        echo -e "${YELLOW}WARNING: /depth topic not found${NC}"
    else
        echo -e "${GREEN}✓${NC} /depth topic found"
    fi
    
    if ! ros2 topic list | grep -q "/dvl_velocity"; then
        echo -e "${YELLOW}WARNING: /dvl_velocity topic not found${NC}"
    else
        echo -e "${GREEN}✓${NC} /dvl_velocity topic found"
    fi
    
    echo ""
}

main() {
    print_header
    
    if [[ $# -eq 0 ]] || [[ "$1" == "-h" ]] || [[ "$1" == "--help" ]]; then
        print_usage
        exit 0
    fi
    
    # Parse experiment type
    EXPERIMENT_TYPE="$1"
    shift
    
    # Default parameters
    AMPLITUDE=50
    DURATION=""
    FREQ_MIN=0.1
    FREQ_MAX=5.0
    NOMINAL_SPEED=0.0
    ACTUATORS="0 1 2 3"
    
    # Preset configurations
    case "$EXPERIMENT_TYPE" in
        quick)
            EXPERIMENT_TYPE="chirp"
            DURATION=30
            AMPLITUDE=30
            echo -e "${GREEN}Using QUICK preset:${NC} 30s chirp, amplitude 30"
            ;;
        full)
            EXPERIMENT_TYPE="chirp"
            DURATION=180
            AMPLITUDE=50
            echo -e "${GREEN}Using FULL preset:${NC} 180s chirp, amplitude 50"
            ;;
        chirp)
            DURATION=${DURATION:-120}
            ;;
        multisine)
            DURATION=${DURATION:-60}
            ;;
        step)
            DURATION=${DURATION:-60}
            ;;
        prbs)
            DURATION=${DURATION:-90}
            ;;
        *)
            echo -e "${RED}ERROR: Unknown experiment type: $EXPERIMENT_TYPE${NC}"
            echo ""
            print_usage
            exit 1
            ;;
    esac
    
    # Parse additional options
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --amplitude)
                AMPLITUDE="$2"
                shift 2
                ;;
            --duration)
                DURATION="$2"
                shift 2
                ;;
            --freq-min)
                FREQ_MIN="$2"
                shift 2
                ;;
            --freq-max)
                FREQ_MAX="$2"
                shift 2
                ;;
            --nominal-speed)
                NOMINAL_SPEED="$2"
                shift 2
                ;;
            --actuators)
                ACTUATORS=""
                shift
                while [[ $# -gt 0 ]] && [[ ! "$1" =~ ^-- ]]; do
                    ACTUATORS="$ACTUATORS $1"
                    shift
                done
                ;;
            *)
                echo -e "${RED}ERROR: Unknown option: $1${NC}"
                exit 1
                ;;
        esac
    done
    
    # Display experiment configuration
    echo -e "${BLUE}Experiment Configuration:${NC}"
    echo "  Type:           $EXPERIMENT_TYPE"
    echo "  Duration:       ${DURATION}s"
    echo "  Amplitude:      $AMPLITUDE"
    echo "  Freq range:     ${FREQ_MIN} - ${FREQ_MAX} Hz"
    echo "  Nominal speed:  ${NOMINAL_SPEED} m/s"
    echo "  Actuators:      $ACTUATORS"
    echo "  Data directory: $DATA_DIR"
    echo ""
    echo -e "${BLUE}📼 ROS bag recording:${NC} Started automatically"
    echo -e "${BLUE}📁 Output:${NC} All files (.mat + bag) saved to same directory"
    echo ""
    
    # Safety check
    run_safety_check
    
    # Check ROS environment
    check_ros
    
        # Create per-experiment data directory (contains options for traceability)
        mkdir -p "$DATA_DIR"

        # Sanitize actuators list to a compact token (e.g. "0-1-2-3")
        ACTS_TOKEN=$(echo "$ACTUATORS" | sed 's/^ *//;s/ *$//;s/  */ /g' | tr ' ' '-')
        # Create timestamped experiment folder name with key options
        EXP_TIMESTAMP=$(date +%Y%m%d_%H%M%S)
        EXP_DIR_NAME="lqr_sysid_${EXPERIMENT_TYPE}_${EXP_TIMESTAMP}_dur${DURATION}_amp${AMPLITUDE}_f${FREQ_MIN}-${FREQ_MAX}_spd${NOMINAL_SPEED}_act${ACTS_TOKEN}"
        EXP_DIR="$DATA_DIR/$EXP_DIR_NAME"
        mkdir -p "$EXP_DIR"

    # Save the options passed into an options.json file for easy traceability
    OPTIONS_FILE="$EXP_DIR/options.json"
    cat > "$OPTIONS_FILE" <<JSON
{
  "experiment_type": "${EXPERIMENT_TYPE}",
  "duration": ${DURATION},
  "amplitude": ${AMPLITUDE},
  "freq_min": ${FREQ_MIN},
  "freq_max": ${FREQ_MAX},
  "nominal_speed": ${NOMINAL_SPEED},
  "actuators": "${ACTUATORS}"
}
JSON

        echo -e "Saved experiment options to: $OPTIONS_FILE"

        # Build command (send output to the experiment directory)
        CMD="python3 $EXPERIMENT_SCRIPT"
        CMD="$CMD --experiment $EXPERIMENT_TYPE"
        CMD="$CMD --duration $DURATION"
        CMD="$CMD --amplitude $AMPLITUDE"
        CMD="$CMD --freq-range $FREQ_MIN $FREQ_MAX"
        CMD="$CMD --nominal-speed $NOMINAL_SPEED"
        CMD="$CMD --actuators $ACTUATORS"
        CMD="$CMD --output-dir $EXP_DIR"
    
    echo -e "${GREEN}Starting experiment...${NC}"
    echo ""
    echo "Command:"
    echo "  $CMD"
    echo ""
    echo "Press Ctrl+C at any time to safely abort"
    echo ""
    
    sleep 2
    
    # Run experiment
    if eval "$CMD"; then
        echo ""
        echo -e "${GREEN}========================================${NC}"
        echo -e "${GREEN}  EXPERIMENT COMPLETED SUCCESSFULLY${NC}"
        echo -e "${GREEN}========================================${NC}"
        echo ""
        echo "Data saved to: $DATA_DIR"
        echo ""
        echo "Next steps:"
        echo "  1. Copy .mat file to your computer"
        echo "  2. Open MATLAB and run:"
        echo "     >> extract_lqr_model('sysid_lqr_${EXPERIMENT_TYPE}_*.mat');"
        echo ""
    else
        echo ""
        echo -e "${RED}========================================${NC}"
        echo -e "${RED}  EXPERIMENT FAILED OR INTERRUPTED${NC}"
        echo -e "${RED}========================================${NC}"
        echo ""
        exit 1
    fi
}

main "$@"
