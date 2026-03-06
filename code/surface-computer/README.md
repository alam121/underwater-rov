# Batman TUV - Surface Computer

## Overview

This is the complete surface-side ROS 2 workspace for the Batman Towed Underwater Vehicle (TUV). It contains all the packages needed to communicate with, control, and visualize the Batman ROV system. The entire development environment is managed by **Pixi** to ensure fully reproducible and isolated builds using the **RoboStack** ecosystem for ROS 2 Humble.

## Packages

This workspace contains the following ROS 2 packages:

- **batman_msgs** - Message definitions for Batman wire protocol
- **batman_interface** - UDP communication interface with Teensy 4.1 microcontroller (includes controller logic)
- **batman_launch** - Launch files and configurations
- **batman_viz** - Visualization assets (URDF, RViz configs, meshes)
- **gscam** - Camera streaming using GStreamer
- **ros_avoidnet_integration** - AI-based image processing
- **proposed_aerial_msgs** - Aerial/ROV message definitions
- **rviz_aerial_plugins** - Custom RViz plugins for ROV visualization

## Quick Start

### Prerequisites

1. **Pixi** - Install from [pixi.sh](https://pixi.sh/):
   ```bash
   curl -fsSL https://pixi.sh/install.sh | bash
   ```
2. **Git** - Required for version control

### Setup and Build

```bash
# Navigate to this directory
cd ~/code_bases/projection-tuv/code/surface-computer

# Install the Pixi environment (includes ROS 2 Humble)
pixi install

# Setup the workspace
pixi run setup

# Build all packages
pixi run build
```

### Running

```bash
# Launch the core Batman system
pixi run launch

# Or enter the shell and use ROS commands directly
pixi shell
ros2 launch batman_launch core.launch.py
```

### Cleaning

```bash
# Clean build artifacts
pixi run clean
```

## Architecture

### batman_interface (Core Communication & Control Layer)

The `BatmanInterfaceComponent` serves as the central communication hub, replacing the older `teensy_interface`. It is architected in multiple layers and includes integrated controller logic:

**1. Component Layer** - Main ROS 2 node orchestrating all subsystems
- Creates and configures all manager classes
- Owns ROS 2 subscribers for commands (joystick, PID, setpoints)
- Wires components together via callbacks
- **Integrated controller logic** for joystick to servo mapping and PID command generation

**2. UDP Layer (`UDPManager`)** - Network abstraction
- Encapsulates POSIX socket implementation
- Background thread for non-blocking reception
- Simple API: `send_to_teensy()`, `onPacketReceived()`

**3. Protocol Layer (`PacketManager`)** - Message translation
- Uses shared `packet.h` from firmware (single source of truth)
- Deserializes binary data to ROS messages
- Serializes ROS messages to binary packets (InPacket, PIDPacket, SetpointPacket)

**4. Spatial Layer (`TransformManager`)** - TF tree management
- Publishes robot state to tf2
- Maintains world → boat → paravane → sensors transform chain
- 50Hz rate-controlled updates

### batman_launch

Central launch file collection:
- `core.launch.py` - Main system
- `cameras.launch.py` - Parameterized camera streaming
- `ai.launch.py` - Image processing
- `matplotlib_plots.launch.py` - Real-time plotting
- `rviz.launch.py` - Visualization

### batman_viz

Contains URDF models, RViz configurations, and mesh files for visualization.

## Development

### Available Tasks

```bash
pixi run setup   # Setup workspace
pixi run build   # Build all packages
pixi run clean   # Clean build artifacts
pixi run test    # Run tests
pixi run launch  # Launch core system
```

### Pixi Shell

Enter an isolated shell with all dependencies:
```bash
pixi shell
# Now use any ROS 2 commands
ros2 topic list
ros2 launch batman_launch core.launch.py
```

## Migration

This workspace was migrated from the old `atl_*` structure on November 5, 2025. See [MIGRATION.md](MIGRATION.md) for details.

### Key Changes
- `atl_*` → `batman_*` package naming
- `teensy_interface` → `batman_interface`
- Traditional ROS workspace → Pixi-managed workspace
- All dependencies now managed by Pixi

## Dependencies

All dependencies are automatically managed by Pixi:
- ROS 2 Humble (via RoboStack)
- GStreamer with plugins
- PyTorch and TorchVision
- OpenCV, Qt5, and visualization tools

## Troubleshooting

### Build fails
```bash
pixi run clean
pixi run build
```

### Missing dependencies
```bash
rm -rf .pixi
pixi install
```

### Camera streaming issues
```bash
# Test GStreamer
gst-inspect-1.0 | grep -E "udpsrc|rtph264depay"
```

## Documentation

- [MIGRATION.md](MIGRATION.md) - Migration guide and history
- [Pixi Documentation](https://pixi.sh/)
- [ROS 2 Humble Docs](https://docs.ros.org/en/humble/)
- [Firmware Repository](../firmware/)

## Contact

For questions or issues, contact the development team.