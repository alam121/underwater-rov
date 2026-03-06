# Joystick Integration in batman_interface

## Overview
The `batman_interface` package now includes **direct joystick integration**, eliminating the need for the separate `atl_passthrough` node. This consolidation removes middleware topics and simplifies the system architecture.

## Changes Made

### 1. Header File Updates (`batman_interface_component.hpp`)
Added the following members to `BatmanInterfaceComponent` class:

```cpp
// Joystick support
#include <sensor_msgs/msg/joy.hpp>
rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subJoystick_;
void subJoystickCb(sensor_msgs::msg::Joy::SharedPtr &&msg);
void trimUpdateTimerCb();

// Joystick state
float yawAxis_, pitchAxis_, rollAxis_;

// Servo trim parameters (runtime adjustable)
float servoTrim1_, servoTrim2_, servoTrim3_, servoTrim4_;
float lastServoTrim1_, lastServoTrim2_, lastServoTrim3_, lastServoTrim4_;

// Timer for parameter updates
rclcpp::TimerBase::SharedPtr trim_update_timer_;

// Mode flag
bool direct_joystick_mode_;
```

### 2. Implementation Updates (`batman_interface_component.cpp`)

#### Constructor Additions
- Declared runtime-adjustable parameters:
  - `servoTrim1`, `servoTrim2`, `servoTrim3`, `servoTrim4` (default: 0.0)
  - `direct_joystick_mode` (default: true)
- Conditionally creates joystick subscription when `direct_joystick_mode=true`
- Creates a 1-second timer to monitor parameter changes
- Initializes axis state variables

#### New Callback: `subJoystickCb()`
Handles incoming joystick messages:
1. Extracts axes: `axes[0]` → yaw, `axes[1]` → pitch, `axes[3]` → roll
2. Applies servo trims to each axis
3. Builds a `Batman::InPacket` with:
   - Header: `0x02`
   - Timestamp: milliseconds since node start
   - Axis values: floats with trims applied
   - Button mask: bits 0-7 from buttons 0-7
   - Sync field: 0
4. Sends packet directly to Teensy via UDP

#### New Callback: `trimUpdateTimerCb()`
Monitors trim parameter changes every 1 second:
- Reads current parameter values
- Compares with last known values
- Logs changes to console
- Updates internal state

### 3. Architecture Changes

#### Before (2-node architecture):
```
joy_node → /joy → atl_passthrough_node → /servos_input → batman_interface → UDP → Teensy
```

#### After (1-node architecture with direct mode):
```
joy_node → /joy → batman_interface → UDP → Teensy
```

#### Fallback (passthrough mode):
```
joy_node → /joy → [external converter] → /servos_input → batman_interface → UDP → Teensy
```

## Configuration

### Direct Joystick Mode (Default)
Launch with default parameters:
```yaml
batman_interface_node:
  ros__parameters:
    direct_joystick_mode: true
    servoTrim1: 0.0
    servoTrim2: 0.0
    servoTrim3: 0.0
    servoTrim4: 0.0
```

### Passthrough Mode (Legacy)
To revert to the old behavior (using `/servos_input` topic):
```yaml
batman_interface_node:
  ros__parameters:
    direct_joystick_mode: false
```

### Runtime Trim Adjustments
Update trims while the node is running:
```bash
ros2 param set /batman_interface servoTrim1 0.05
ros2 param set /batman_interface servoTrim2 -0.03
ros2 param set /batman_interface servoTrim3 0.02
ros2 param set /batman_interface servoTrim4 0.0
```

The trim timer will detect changes and log them:
```
[INFO] [batman_interface]: servoTrim1 updated: 0.000 -> 0.050
[INFO] [batman_interface]: New servo trims: [0.050, -0.030, 0.020, 0.000]
```

## Benefits

### 1. **Code Consolidation**
- Eliminated `atl_passthrough` package entirely
- Single node handles both joystick input and Teensy communication
- Reduced system complexity

### 2. **Performance**
- Removed middleware topic overhead
- Direct UDP transmission reduces latency
- Fewer ROS nodes to manage

### 3. **Maintainability**
- Single codebase for joystick handling
- Easier to debug and modify
- Clear separation of concerns within one component

### 4. **Flexibility**
- `direct_joystick_mode` flag allows fallback to legacy behavior
- Runtime-adjustable servo trims
- Easy to extend with additional joystick features

## Joystick Mapping

| Axis | Index | Function | Trim Parameter |
|------|-------|----------|----------------|
| Yaw  | 0     | axis1    | servoTrim1     |
| Pitch| 1     | axis2    | servoTrim2     |
| Roll | 3     | axis3    | servoTrim3     |
| -    | -     | -        | servoTrim4     |

**Note:** `servoTrim4` is declared but not currently used (reserved for future use).

## Button Mapping

Buttons 0-7 are packed into a single byte bitmask:
- Button 0 → bit 0 (0x01)
- Button 1 → bit 1 (0x02)
- Button 2 → bit 2 (0x04)
- Button 3 → bit 3 (0x08)
- Button 4 → bit 4 (0x10)
- Button 5 → bit 5 (0x20)
- Button 6 → bit 6 (0x40)
- Button 7 → bit 7 (0x80)

See `batman_msgs/packet.h` for button definitions:
- `BUTTON_ROLL_ENABLE` = 0x01
- `BUTTON_ROLL_DISABLE` = 0x02
- `BUTTON_DEPTH_ENABLE` = 0x04
- `BUTTON_DEPTH_DISABLE` = 0x08
- `BUTTON_PITCH_ENABLE` = 0x10
- `BUTTON_PITCH_DISABLE` = 0x20

## Packet Format

### Batman::InPacket (sent to Teensy)
```cpp
struct InPacket {
    uint8_t header;       // 0x02
    uint32_t time;        // milliseconds since node start
    float axis1;          // Yaw (with trim applied)
    float axis2;          // Pitch (with trim applied)
    float axis3;          // Roll (with trim applied)
    uint8_t buttons_mask; // 8-bit button mask
    uint32_t sync;        // Always 0
} __attribute__((packed));
```

**Total size:** 22 bytes

## Testing

### Verify Component Registration
```bash
cd /home/risc/rov
source install/setup.bash
ros2 component types | grep batman
```

**Expected output:**
```
batman_interface
  batman::BatmanInterfaceComponent
```

### Test Direct Joystick Mode
```bash
# Terminal 1: Launch joy_node
ros2 run joy joy_node

# Terminal 2: Launch batman_interface
ros2 run batman_interface batman_interface_node

# Terminal 3: Monitor joystick data
ros2 topic echo /joy

# Verify UDP packets are sent to Teensy (192.168.2.11:1560)
```

### Test Passthrough Mode
```bash
# Launch with passthrough mode
ros2 run batman_interface batman_interface_node --ros-args -p direct_joystick_mode:=false

# Launch external converter (e.g., old atl_passthrough)
# batman_interface will subscribe to /servos_input
```

## Migration from atl_passthrough

### Old Launch File Pattern
```python
# OLD: Separate nodes
Node(
    package='joy',
    executable='joy_node',
    name='joy_node',
),
Node(
    package='atl_passthrough',
    executable='atl_passthrough_node',
    name='atl_passthrough_node',
    parameters=[{
        'servoTrim1': 0.0,
        'servoTrim2': 0.0,
        'servoTrim3': 0.0,
        'servoTrim4': 0.0,
    }]
),
Node(
    package='teensy_interface',
    executable='teensy_interface_node',
    name='teensy_interface_node',
),
```

### New Launch File Pattern
```python
# NEW: Consolidated batman_interface
Node(
    package='joy',
    executable='joy_node',
    name='joy_node',
),
Node(
    package='batman_interface',
    executable='batman_interface_node',
    name='batman_interface_node',
    parameters=[{
        'direct_joystick_mode': True,
        'servoTrim1': 0.0,
        'servoTrim2': 0.0,
        'servoTrim3': 0.0,
        'servoTrim4': 0.0,
    }]
),
```

**Result:** 3 nodes → 2 nodes, `/servos_input` topic eliminated.

## Future Enhancements

1. **Advanced Joystick Features**
   - Dead zones for axes
   - Exponential response curves
   - Button-triggered actions (e.g., arming/disarming)

2. **Dynamic Reconfigure**
   - GUI for trim adjustments
   - Real-time axis monitoring

3. **Multi-Joystick Support**
   - Support for multiple joystick devices
   - Custom axis/button mappings per device

4. **Diagnostics**
   - Publish joystick health status
   - Monitor UDP send failures
   - Track packet loss

## Summary

The joystick integration into `batman_interface` successfully consolidates functionality from `atl_passthrough`, resulting in:
- ✅ **Simpler architecture** (1 less node)
- ✅ **Lower latency** (direct UDP transmission)
- ✅ **Better maintainability** (single codebase)
- ✅ **Backward compatibility** (passthrough mode available)
- ✅ **Runtime configurability** (adjustable trims)

**Next Steps:**
1. Update `batman_launch` to use new direct joystick mode
2. Remove `atl_passthrough` package entirely
3. Test full system integration with Teensy hardware
4. Update documentation and launch files
