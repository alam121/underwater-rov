# Batman Surface Computer Migration Guide

## Overview

This document describes the migration of the Batman ROV ROS 2 packages from the old `atl_*` workspace structure to the new `surface-computer` workspace managed with Pixi.

## Migration Date

November 5, 2025

## Changes

### Packages Migrated

The following packages have been migrated from `/home/risc/rov/src/` to `/home/risc/code_bases/projection-tuv/code/surface-computer/src/`:

1. **batman_msgs** - ROS 2 message definitions for Batman wire protocol
2. **batman_interface** - Replaces `teensy_interface`, handles UDP communication with Teensy and includes integrated controller logic
3. **batman_launch** - Launch files and configurations
4. **batman_viz** - Visualization package with URDF and RViz configs
5. **gscam** - Camera streaming using GStreamer
6. **ros_avoidnet_integration** - AI-based image processing
7. **proposed_aerial_msgs** - Aerial/ROV message definitions
8. **rviz_aerial_plugins** - Custom RViz plugins for aerial/ROV visualization

**Note:** The `atl_passthrough` and `batman_controller` packages were NOT migrated as their functionality has been integrated directly into `batman_interface`.

### Key Changes

#### Pixi Configuration (`pixi.toml`)

- **Removed**: `teensy_interface` symlink setup
- **Updated**: Launch command now uses `batman_launch` instead of `teensy_interface`
- **Added**: Additional ROS 2 dependencies:
  - Image processing: `ros-humble-image-transport`, `ros-humble-cv-bridge`, `ros-humble-camera-*`
  - Visualization: `ros-humble-rviz-*`, `ros-humble-interactive-markers`
  - GStreamer: `gstreamer`, `gst-plugins-*`
  - AI/ML: `pytorch`, `torchvision`, `pillow`
  - Navigation: `ros-humble-nav-msgs`, `ros-humble-tf2-geometry-msgs`

#### Dependencies (`dependencies.repos`)

- **Removed**: `atl_msgs` git dependency (no longer needed)
- All packages are now self-contained in the `src/` directory

## Usage

### Initial Setup

```bash
# Install pixi if not already installed
curl -fsSL https://pixi.sh/install.sh | bash

# Navigate to surface-computer directory
cd ~/code_bases/projection-tuv/code/surface-computer

# Setup the environment (creates pixi environment)
pixi run setup
```

### Building

```bash
# Build all packages
pixi run build

# Or use the shorthand
pixi build
```

### Running

```bash
# Launch the core Batman system
pixi run launch

# Or on specific platforms:
pixi run -e default launch
```

### Cleaning

```bash
# Clean build artifacts
pixi run clean
```

### Testing

```bash
# Run tests
pixi run test
```

## Package Details

### batman_interface

- **Purpose**: Replaces `teensy_interface` for UDP communication with Teensy microcontroller and includes integrated controller logic
- **Key Features**:
  - UDP server for bi-directional communication
  - Publishes OutPacket messages (sensor data from Teensy)
  - Subscribes to InPacket messages (commands to Teensy)
  - Publishes IMU data and transforms
  - **Integrated controller logic** - joystick to servo mapping, PID command generation (replaces old `atl_passthrough`/`batman_controller`)

### batman_launch

- **Purpose**: Central launch file collection
- **Key Launch Files**:
  - `core.launch.py` - Main system launch
  - `cameras.launch.py` - Parameterized camera launch
  - `ai.launch.py` - Image processing with AI
  - `matplotlib_plots.launch.py` - Real-time plotting
  - `rviz.launch.py` - Visualization

### batman_controller

- **Purpose**: Joystick to servo command mapping
- **Features**:
  - Joystick input processing
  - PID control command generation
  - Setpoint command generation

### batman_viz

- **Purpose**: Visualization assets
- **Contents**:
  - URDF models
  - RViz configurations
  - Meshes and models

## Dependencies

The complete ROS 2 dependency tree is managed by Pixi. All required packages are automatically installed when you run `pixi install` or any `pixi run` command.

### Key System Dependencies

- ROS 2 Humble
- GStreamer 1.0 with plugins
- PyTorch and TorchVision (for AI image processing)
- Qt5 (for RViz plugins)

## Troubleshooting

### Build Issues

If you encounter build issues:

```bash
# Clean and rebuild
pixi run clean
pixi run build
```

### Missing Dependencies

If dependencies are missing:

```bash
# Reinstall pixi environment
rm -rf .pixi
pixi install
```

### GStreamer Issues

If camera streaming doesn't work:

```bash
# Test GStreamer installation
gst-inspect-1.0 | grep -E "udpsrc|rtph264depay|h264parse|avdec_h264"
```

## Migration Notes

### What Changed

1. **Package Naming**: Transitioned from `atl_*` to `batman_*`
2. **Interface Package**: `teensy_interface` → `batman_interface` (with integrated controller logic)
3. **Controller Integration**: `atl_passthrough`/`batman_controller` functionality now built into `batman_interface`
4. **Workspace Management**: Traditional ROS 2 workspace → Pixi-managed workspace
5. **Dependency Management**: Manual ROS 2 dependencies → Pixi automatic dependency resolution

### What Stayed the Same

1. ROS 2 message definitions structure
2. Core functionality of each package
3. Launch file parameters and configurations
4. Network communication protocols

## Future Work

- [ ] Add automated testing in CI/CD
- [ ] Docker containerization support
- [ ] Multi-platform testing (macOS, Linux)
- [ ] Performance profiling and optimization

## References

- [Pixi Documentation](https://pixi.sh/)
- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Batman Firmware Repository](../../firmware/)

## Contact

For questions or issues, contact the development team.
