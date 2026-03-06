# Batman Surface Computer - Quick Start Guide

## Overview

This is the complete ROS 2 workspace for the Batman TUV surface computer, managed with Pixi for reproducible builds.

## Package List

```
batman_interface      - Core communication & controller (replaces teensy_interface + atl_passthrough)
batman_launch         - Launch files and configurations
batman_msgs           - Message definitions (InPacket, OutPacket, etc.)
batman_viz            - Visualization (URDF, RViz, meshes)
gscam                 - Camera streaming (GStreamer)
ros_avoidnet_integration   - AI image processing
proposed_aerial_msgs  - Aerial/ROV message types
rviz_aerial_plugins   - Custom RViz plugins
```

## First Time Setup

```bash
# 1. Install Pixi (if not already installed)
curl -fsSL https://pixi.sh/install.sh | bash

# 2. Navigate to workspace
cd ~/code_bases/projection-tuv/code/surface-computer

# 3. Install environment
pixi install

# 4. Setup workspace
pixi run setup

# 5. Build all packages
pixi run build
```

## Daily Usage

```bash
# Enter Pixi shell (activates ROS 2 environment)
pixi shell

# Launch the Batman system
ros2 launch batman_launch core.launch.py

# Or run directly without entering shell
pixi run launch
```

## Common Commands

```bash
# Build
pixi run build

# Clean
pixi run clean

# Test
pixi run test

# Launch specific components
ros2 launch batman_launch cameras.launch.py camera_id:=1 port:=5600
ros2 launch batman_launch rviz.launch.py
ros2 launch batman_launch matplotlib_plots.launch.py
```

## Package Details

### batman_interface
**What it does:** Core communication hub with integrated controller logic
- UDP communication with Teensy 4.1
- Joystick to servo command mapping
- PID control packet generation
- IMU data publishing
- TF tree management

**Topics:**
- Subscribes: `/joy`, `/pid_values`, `/setpoints`
- Publishes: `/imu`, `/depth`, `/out_packet`, `/tf`

### batman_launch
**What it does:** Central launch file repository

**Key files:**
- `core.launch.py` - Main system
- `cameras.launch.py` - Camera streaming
- `rviz.launch.py` - Visualization
- `matplotlib_plots.launch.py` - Real-time plotting

### batman_viz
**What it does:** Visualization assets

**Contents:**
- URDF robot models
- RViz configurations
- 3D meshes

## Troubleshooting

### Build fails
```bash
pixi run clean
pixi run build
```

### Environment corrupted
```bash
rm -rf .pixi
pixi install
pixi run setup
pixi run build
```

### Camera not working
```bash
# Check GStreamer
gst-inspect-1.0 | grep udpsrc
```

## Network Configuration

The system expects:
- **Teensy IP**: 192.168.1.177 (or configured in launch files)
- **Teensy Port**: 8888
- **Camera Ports**: 5600, 5601, 5602, 5603

## File Locations

```
surface-computer/
├── pixi.toml              # Pixi configuration
├── dependencies.repos     # External dependencies (currently empty)
├── src/                   # All ROS 2 packages
├── build/                 # Build artifacts (generated)
├── install/               # Install space (generated)
└── log/                   # Build logs (generated)
```

## Next Steps

1. **Test the build**: `pixi run build`
2. **Launch core system**: `pixi run launch`
3. **Open RViz**: `ros2 launch batman_launch rviz.launch.py`
4. **Start cameras**: `ros2 launch batman_launch cameras.launch.py camera_id:=1 port:=5600`

## Documentation

- [README.md](README.md) - Full documentation
- [MIGRATION.md](MIGRATION.md) - Migration history and details
- [Pixi Docs](https://pixi.sh/)
- [ROS 2 Humble](https://docs.ros.org/en/humble/)

## Support

For issues or questions, contact the development team.
