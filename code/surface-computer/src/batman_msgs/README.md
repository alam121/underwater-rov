batman_msgs
=============

This package contains ROS message definitions that mirror the packed C++ structs
defined in `packet.h` (Batman namespace). These messages are intended for use
on the ROS side (bridge nodes) to represent the device's wire-format packets
in a typed, rosidl-generated form.

Messages included:
- `InPacket` - controller input packet (ROS -> device)
- `OutPacket` - telemetry packet (device -> ROS)
- `JoystickInput` - volatile joystick inputs
- `PIDPacket` - PID parameter update packet
- `SetpointPacket` - simple setpoint packet

Units and wire scaling are preserved in the message field comments (e.g. depth
in cm, temperature in centi-degrees). Bridge nodes should convert to/from
human-friendly units (meters, degrees C) when publishing higher-level topics.

Build
-----
This package is a message-only package. Build it in a ROS 2 workspace with:

```bash
colcon build --packages-select batman_msgs
```
