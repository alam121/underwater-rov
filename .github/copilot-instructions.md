# GitHub Copilot Instructions

This document describes how GitHub Copilot should behave when assisting with this repository. Treat these rules as the single source of truth and keep them updated whenever the project structure or workflows change in a meaningful way.

## 1. Repository Scanning Strategy

- Focus analysis on source and documentation files (`.cpp`, `.hpp`, `.c`, `.py`, `.rs`, `.md`, `.launch.xml/.py`, `.yaml`).
- Ignore generated artifacts and logs (`build/`, `install/`, `log/`, `compile_commands.json`, `*.bag`, `*.db3`, `*.csv` captures, and any `COLCON_IGNORE` directories).
- When a new subsystem or package is added, document it here so future assistance reflects the current architecture.
- **Experiment data lives in `~/ROSBAGS/`** with descriptive timestamped directories; never hardcode bag paths in analysis scripts.

## 2. Environment and Dependency Management

**CRITICAL: Both workspaces use Pixi for environment management:**

- **Surface Computer (`code/surface-computer/`)**: Uses Pixi (RoboStack ROS 2 Humble) for reproducible builds and launches
- **Firmware (`code/firmware/`)**: Uses Pixi for embedded development environments

**Surface Computer (`code/surface-computer/`):**
- Dependencies: Managed via Pixi (RoboStack ROS 2 Humble)
- Build: `pixi run build` (orchestrates colcon with proper cmake/python configuration)
- Source environment: `source install/setup.bash` (overlays workspace packages onto ROS 2 base)
- Python scripts: Run with system Python or ROS 2 Python (do NOT use `pixi run python3`)
- Launch: `pixi run rov` (record + AI), `pixi run rv` (record only), `pixi run rvai` (no record + AI)

**Firmware (`code/firmware/`):**
- Dependencies: Managed via Pixi
- Build: `pixi run build` (runs PlatformIO)
- Flash: `pixi run upload` (requires Teensy connected)
- Monitor serial: `pixi run monitor`
- Clean: `pixi run clean`

## 3. Project Overview

- **Surface Computer (`code/surface-computer/src`)**: ROS 2 humble workspace with packages such as:
	- `batman_interface`: C++ component node bridging ROS topics to UDP transport with Teensy 4.1. Handles joystick→servo mapping, PID packet forwarding, IMU/depth/DVL publishing, and TF management. Uses `rclcpp::NodeOptions` for composition support.
	- `batman_launch`: Python launch files orchestrating multi-node bringup. Respect declared parameters and remappings. Core launch: `all.launch.py` (system-wide), `rviz.launch.py` (visualization), `cameras.launch.py` (GStreamer).
	- `batman_msgs` & `proposed_aerial_msgs`: `.msg`/`.srv` interface definitions. Maintain backward compatibility when modifying message layouts.
	- `batman_packet`: Header-only ament package providing shared packet definitions for communication protocol.
	- `batman_viz` & `rviz_aerial_plugins`: Visualization/telemetry tooling (URDF, custom RViz panels for flight info/PID tuning). Follow RViz plugin patterns and Qt widget conventions. PID values persist to `code/surface-computer/values/pid_values_*_latest.txt`.
	- `gscam`, `image_processor_pkg`: Sensor ingest and computer vision components; leverage existing camera calibration and synchronization utilities.
- **Firmware (`code/firmware/src`)**: PlatformIO project targeting Teensy 4.1. Core modules: `ActuatorManager` (PID execution, servo mapping via control-effectiveness matrix), `NetworkManager` (UDP/Ethernet), `VehicleManager` (state coordination). Device drivers in `src/devices/`. Honor FreeRTOS task scheduling and timing constraints where applicable.
- **Shared Packet Definitions (`code/packet/`)**: ROS 2 ament package (batman_packet) exposing serialization headers under `include/batman/packet.h`. Defines `InPacket` (ROS→Teensy: joystick + button mask), `OutPacket` (Teensy→ROS: IMU/depth/DVL/leak), `PIDPacket`, `SetpointPacket`. Keep protocol changes synchronized across surface computer and firmware; rebuild both after packet changes.
- **Python Utilities (`code/utils/`)**: 
	- `controllers/`: System identification experiment scripts (depth/pitch/roll/yaw/LQR). Each extends `rclcpp.Node`, runs ROS 2 publishers/subscribers, accepts CLI args via `argparse`. Use `run_sysid_experiment.sh` wrapper for automated bag recording.
	- `analysis/`: Post-experiment data extraction (ROS bag→CSV/MATLAB), plotting, model validation. Scripts expect bag paths as CLI arguments (no hardcoded paths).
	- `scripts/`: Shell wrappers (`run_sysid_experiment.sh`, `run_lqr_experiment.sh`, `shutdown_ros.sh`) that integrate with pixi tasks.
- **Documentation Hub (`code/utils/docs/`)**: `CHANGELOG_ROADMAP.md` (authoritative change log), experiment guides, workflow diagrams. Consult before making suggestions.
- **Values (`code/surface-computer/values/`)**: Runtime-tuned PID history logs and latest values. Treat files as artifacts; UI widgets read/write these on enable/disable.

## 4. Build, Test, and Deployment Workflows

**Surface Computer ROS 2 Build:**
- Location: `code/surface-computer/`
- Build: `pixi run build` (orchestrates colcon with proper cmake/python configuration for ROS 2 Humble)
- Source after build: `source install/setup.bash` (overlays workspace packages onto ROS 2 base)
- Testing: `colcon test --packages-select <package>` for targeted tests
- Launch: `pixi run rov` (full system with recording + AI), `pixi run rv` (recording only), `pixi run rvai` (AI only)
- Clean: `pixi run clean`
- Aliases: `bb` → build shortcut (check user's `.bashrc` for project-specific aliases)

**Firmware Build:**
- Location: `code/firmware/`
- Build: `pixi run build` (compiles for Teensy 4.1 using PlatformIO)
- Flash: `pixi run upload` (requires Teensy connected)
- Monitor serial: `pixi run monitor`
- Clean: `pixi run clean`
- Dependencies: Managed in `platformio.ini` (Eigen, QNEthernet, BlueRobotics sensors, ArduinoJson, PID library)

**Packet Library Workflow:**
- Location: `code/packet/`
- After editing `include/batman/packet.h`: Must rebuild BOTH surface-computer (colcon) AND firmware (pixi pio)
- Surface rebuild: `cd code/surface-computer && colcon build --packages-select batman_interface batman_msgs`
- Firmware rebuild: `cd code/firmware && pixi run build`
- Common mistake: Forgetting to rebuild firmware after packet changes leads to deserialization errors

**Experiment Workflows:**
- Run sysid experiments: `cd code/surface-computer && pixi run run_sysid -- depth --steps 3 --pid 0.5 0.05 0.1`
- Background execution: `pixi run run_sysid_bg -- pitch --steps 4` (logs to `/tmp/sysid_*.log`)
- LQR experiments: `pixi run run_lqr -- chirp --amplitude 50 --duration 120`
- Pixi tasks source `install/setup.bash` automatically before running scripts

## 5. Coding Standards and Review Heuristics

- **C++ (ROS 2 and firmware)**:
	- Use C++17 features already adopted (structured bindings, `std::chrono`, smart pointers). favor `rclcpp::Node` inheritance and RAII for resources.
	- Follow existing logging conventions (`RCLCPP_INFO/ERROR`, PlatformIO logging utilities). Guard hardware access with sanity checks and timeouts.
	- For ROS parameters, declare in constructors, provide sane defaults, and document expected ranges.
- **Python**:
	- **Surface Computer**: Run Python scripts directly with system/ROS Python (e.g., `python3 script.py`). Do NOT use `pixi run python3`.
	- **Firmware**: Use `pixi run python3` for any Python scripts in firmware workspace.
- **Documentation**:
	- Keep README/QUICKSTART/SYSID guides aligned with code changes. Document new launch parameters, topics, or firmware features immediately.
	- Reference this instruction file in PRs when process changes occur.
	- Do not generate new `.md` files in responses unless explicitly instructed to do so; prefer editing existing `.md` files when changes are required.
- **Testing expectations**:
	- Add or update unit/system tests alongside behavior changes (e.g., `pytest` utilities, ROS launch tests, PlatformIO unity tests where available).
	- When hardware-in-the-loop is required, note assumptions and fallback simulation steps.

## 6. Ongoing Maintenance of These Instructions

- Whenever major architectural changes, new packages, or new build tasks are introduced, update this document before or alongside code changes.
- Note deprecated components so Copilot does not suggest outdated APIs or launch files.
- Record environment migrations (e.g., ROS distribution upgrades, board swaps) and new mandatory tools.
- If uncertainty exists about repository behavior, prompt the user to clarify rather than guessing.

## 7. Architecture & Data Flow Patterns

**Critical Architectural Insights:**
- **Cascaded Depth Control**: Depth PID outputs a pitch command → becomes Pitch PID setpoint → Pitch PID drives servos. Depth changes are indirect via pitch angle. Output constrained to safe pitch angles.
- **Control Effectiveness Matrix**: Firmware `ActuatorManager` maps 3-axis commands (roll/pitch/yaw) → 4 servo PWM outputs via control-effectiveness matrix. This is THE authoritative servo sign convention location.
- **Button Mask Protocol**: Joystick buttons encoded as bitmask (`buttons_mask` in `InPacket`). Specific bits enable/disable PIDs (e.g., bit 0/1 = roll enable/disable, bit 6/7 = pitch, bit 3/4 = depth). Defined in `packet.h`.
- **Burst Publishing Pattern**: Safety-critical commands (PID enable/disable during experiments) use burst publishing (5 Hz × 2s = 10 messages) to overcome UDP packet loss. See `sysid_*_controller.py` for `publish_button_mask_burst()` implementations.
- **Towed Vehicle Constraints**: Surge velocity is measured but NOT controlled (surface boat sets speed). System ID models have 5 controllable states (sway/heave/roll/pitch/yaw); surge is exogenous input. LQR models valid within ±10-20% of identification speed.
- **ROS 2 Component Architecture**: `batman_interface` uses `rclcpp::NodeOptions` for composition support, enabling both standalone and component-based deployment.

**Experiment Data Flow:**
1. User runs `pixi run run_sysid -- <axis> <args>` from `code/surface-computer/`
2. Pixi task sources `install/setup.bash`, changes to `../utils/scripts/`, runs shell wrapper
3. Shell wrapper (`run_sysid_experiment.sh`) starts `ros2 bag record` in background, waits 2s for initialization
4. Python controller script (`sysid_*_controller.py`) runs as ROS 2 node: publishes setpoints/PID gains, subscribes to `/out_packet` for feedback
5. Bag saves to `~/ROSBAGS/<experiment>_<timestamp>/` with descriptive names including PID gains, magnitude, steps
6. Post-experiment: `extract_bag_data.py` converts `.db3` → CSV for MATLAB/Python analysis
7. MATLAB scripts (`extract_lqr_model.m`, `design_lqr_controller.m`) generate state-space models and LQR gains

**Topic Naming Patterns:**
- Sensor outputs: `/imu`, `/depth`, `/dvl_velocity`, `/ping`
- Controller inputs: `/set_depth`, `/set_pitch`, `/set_roll`, `/set_yaw` (Float32)
- PID configuration: `/depth_pid_values`, `/pitch_pid_values`, etc. (Float32MultiArray: [P, I, D])
- Raw joystick: `/joy` (sensor_msgs/Joy), processed mask: `/joy/buttons_mask` (UInt8)
- Network packets: `/out_packet` (batman_msgs/OutPacket from Teensy), `/in_packet` (to Teensy)

**File Persistence Conventions:**
- PID values: `code/surface-computer/values/pid_values_<axis>_latest.txt` (single line: P I D)
- PID history: `code/surface-computer/values/pid_values_<axis>_history.txt` (timestamped entries)
- Setpoint values: `code/surface-computer/values/desired_<axis>_latest.txt`
- RViz widgets read these on startup, write on enable/disable button clicks

**Common Pitfalls to Avoid:**
- Forgetting to rebuild firmware after packet.h changes (leads to silent UDP deserialization failures)
- Hardcoding bag paths (always use CLI args; bags in `~/ROSBAGS/` with descriptive names)
- Disabling all PIDs during experiments (keep roll PID enabled for stability except during roll experiments)
- Assuming linear dynamics across wide speed ranges (towed vehicle is highly nonlinear; use multi-amplitude PRBS for sysid)

## 8. Observations & Recent Changes

Do not duplicate detailed changelog entries in this file. The canonical changelog (including operational observations and recent integration notes) is maintained at `code/utils/docs/CHANGELOG_ROADMAP.md`.

Copilot should consult and summarize `code/utils/docs/CHANGELOG_ROADMAP.md` to understand the most recent changes before making suggestions or edits.

After each coding session, please append a brief entry to `code/utils/docs/CHANGELOG_ROADMAP.md` containing:

- Date and one-line summary
- Files edited (comma-separated)
- Short reasoning or important notes (2–3 lines)

DONT HOWEVER MAKE A CHANGELOG ENTRY UNLESS INSTRUCTED TO DO SO, BECAUSE SOME CHANGES ARE NOT MEANT TO BE RECORDED IN THE CHANGELOG. This keeps `copilot-instructions.md` concise while preserving the authoritative, evolving history in the changelog file.
