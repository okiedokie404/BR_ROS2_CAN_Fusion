# can_fusion_odom

ROS2 driver package for CAN-based encoder+IMU sensor fusion odometry system.

Reads dual encoder and IMU data from ESP32 via CAN bus and publishes ROS2 odometry messages.

**Key Features:**
- 🚀 Real-time CAN bus communication at 100 Hz
- 📊 Dual encoder + IMU sensor fusion
- 🔄 Automatic unit conversion (mm → meters, degrees → radians)
- 🎯 Clean topic names for easy integration
- 🔌 Compatible with ROS2 nav2 stack
- **🎛️ Optional PID velocity control with adjustable parameters**
- **🤖 Integrated with chassis_control for mecanum drive**

## Three Modes Available

### 1. Odometry Only (Basic)
Reads encoder/IMU data from ESP32 and publishes odometry without motor control.

```bash
ros2 launch can_fusion_odom can_fusion_odom.launch.py
```

### 2. Odometry + PID Velocity Control (Standalone)
Adds closed-loop velocity control - responds to `/cmd_vel` and sends motor commands via CAN.

```bash
ros2 launch can_fusion_odom can_fusion_odom_pid.launch.py enable_control:=true
```

### 3. Chassis Control Integration (Recommended for Mecanum)
Integrates with chassis_control for 4-wheel mecanum drive control.

```bash
ros2 launch can_fusion_odom chassis_integration.launch.py enable_control:=true
```

**📖 Documentation:**
- **[INTEGRATION.md](INTEGRATION.md)** - Complete integration guide (chassis control, PID tuning, testing)
- **Quick Reference:** See INTEGRATION.md sections for setup, configuration, and troubleshooting

## CAN Bus Architecture

```
can0 (500 kbit/s):  ESP32 → Encoders + IMU → can_fusion_odom
can1 (990 kbit/s):  chassis_control → 4x DM Drives → Motors
```

## Overview

This package receives data from the ESP32 dead reckoning system via CAN bus (can0) and publishes:
- Position and orientation (odometry)
- Distance traveled
- IMU orientation

### System Architecture

```
┌─────────────────┐
│  Encoder 1 & 2  │──┐
│  (Quadrature)   │  │
└─────────────────┘  │
                     ├──> ESP32 ──[CAN 500k]──> Orange Pi (can0) ──> ROS2
┌─────────────────┐  │        100 Hz                  can_fusion_odom
│  HWT901B IMU    │──┘
│  (200 Hz)       │
└─────────────────┘
```

## Hardware Configuration

### CAN Bus
- **Interface**: can0 on Orange Pi
- **Bitrate**: 500 kbit/s (default) or 1000 kbit/s
- **Protocol**: CAN 2.0 (standard 11-bit ID)
- **Transceiver**: SN65HVD230

### ESP32 Configuration
- **CAN TX**: GPIO 22
- **CAN RX**: GPIO 21
- **Send Rate**: 100 Hz (every 10ms)
- **Encoders**: 2x quadrature, 4x decoding
- **IMU**: HWT901B at 200 Hz (internal)

## CAN Frame Protocol

| ID | DLC | Bytes 0-3 | Bytes 4-7 | Unit | Status |
|----|-----|-----------|-----------|------|--------|
| 0x310 | 8 | x (float32) | y (float32) | mm | ✅ Implemented |
| 0x311 | 8 | x_length (float32) | y_length (float32) | mm | ✅ Implemented |
| 0x312 | 8 | length (float32) | currentLength (float32) | mm | ⏳ Reserved |
| 0x313 | 8 | yaw (float32) | circle (float32) | deg, count | ⏳ Reserved |

**Note**: Frames 0x312 and 0x313 are not yet sent by the ESP32 but are supported by this node.

## Installation

### Prerequisites

```bash
# Install python-can
pip install python-can

# Or via apt (Ubuntu/Debian)
sudo apt install python3-can
```

### Build

```bash
cd ~/ros2_ws/src
cp -r /path/to/can_fusion_odom .
cd ~/ros2_ws
colcon build --packages-select can_fusion_odom
source install/setup.bash
```

## Usage

### 1. Set up CAN interface

```bash
# Bring up can0 at 500 kbit/s (matching ESP32 default)
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up

# Verify
ip -details link show can0
```

### 2. Run the node

```bash
# Using launch file (recommended)
ros2 launch can_fusion_odom can_fusion_odom.launch.py

# Or run directly
ros2 run can_fusion_odom can_fusion_odom_node

# With custom parameters
ros2 launch can_fusion_odom can_fusion_odom.launch.py can_bitrate:=1000000
```

### 3. Monitor topics

```bash
# List topics
ros2 topic list

# Echo pose data
ros2 topic echo /pose

# Echo odometry
ros2 topic echo /odom_raw

# Check data rate (should be ~100 Hz)
ros2 topic hz /pose
```

## Published Topics

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/pose` | `geometry_msgs/Pose2D` | 100 Hz | 2D pose (x, y, theta) in meters and radians |
| `/odom_raw` | `nav_msgs/Odometry` | 100 Hz | Raw odometry (unfiltered, for EKF input) |
| `/distance` | `std_msgs/Float32MultiArray` | 100 Hz | Distance traveled [x_length, y_length] in meters |
| `/imu` | `sensor_msgs/Imu` | 100 Hz | IMU orientation (available when 0x313 implemented) |

**Notes:**
- All position data is automatically converted from mm (ESP32) to meters (ROS2 standard)
- `/odom_raw` is intended as input to robot_localization or similar EKF nodes
- Filtered odometry output from EKF typically publishes to `/odom`

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `can_interface` | string | `can0` | CAN interface name |
| `can_bitrate` | int | 500000 | CAN bitrate (must match ESP32) |
| `frame_id` | string | `base_link` | Child frame ID for odometry |
| `publish_rate` | float | 100.0 | Expected data rate from ESP32 |

## Configuration Files

### config/can_fusion_odom_params.yaml

```yaml
can_fusion_odom_node:
  ros__parameters:
    can_interface: "can0"
    can_bitrate: 500000
    frame_id: "base_link"
    publish_rate: 100.0
```

Load with:
```bash
ros2 run can_fusion_odom can_fusion_odom_node --ros-args --params-file config/can_fusion_odom_params.yaml
```

## Coordinate Frames

### Odometry Frame Convention
- **X-axis**: Forward (encoder 1 direction)
- **Y-axis**: Left (encoder 2 direction, inverted in ESP32)
- **Z-axis**: Up (right-hand rule)
- **Yaw**: Rotation around Z-axis (0-360°)

### Units
- **Position**: meters (converted from mm)
- **Distance**: meters (converted from mm)
- **Angles**: radians (converted from degrees)

## Troubleshooting

### CAN bus not available

```bash
# Check if can0 exists
ip link show can0

# If not, check Orange Pi CAN configuration
# Enable can0-m0 in orangepi-config and reboot
```

### No data received

```bash
# Check if ESP32 is sending
candump can0

# Should see frames like:
#   can0  310   [8]  XX XX XX XX XX XX XX XX
#   can0  311   [8]  XX XX XX XX XX XX XX XX

# If no frames, check:
# 1. CAN bitrate matches ESP32 (500000 or 1000000)
# 2. CANH/CANL wiring
# 3. 120Ω termination resistors at both ends
# 4. ESP32 is powered and running
```

### Wrong bitrate

ESP32 and Orange Pi bitrates must match exactly:

| ESP32 | Orange Pi |
|-------|-----------|
| 500000 | `ip link set can0 type can bitrate 500000` |
| 1000000 | `ip link set can0 type can bitrate 1000000` |

### Data looks incorrect

- **Units**: This node converts mm → meters automatically
- **Coordinate system**: Check if axes match your robot's orientation
- **Scaling**: Verify `TICKS_PER_MILLIMETER` in ESP32 code

## Integration with Navigation Stack

This node publishes standard ROS2 messages compatible with nav2 and robot_localization:

### With robot_localization (Recommended)

Use this node's raw odometry as input to an Extended Kalman Filter:

```bash
# Install robot_localization
sudo apt install ros-humble-robot-localization

# Example EKF configuration (add to your launch file)
# The EKF will fuse /odom_raw with other sensors and publish filtered /odom
```

### Visualization in RViz2

```bash
# Launch RViz2
ros2 run rviz2 rviz2

# Add displays:
# - Odometry (topic: /odom_raw) - Shows raw encoder+IMU odometry
# - TF - Shows coordinate frame transforms
# - Robot Model (if you have a URDF)
```

### Publishing TF transforms

The node publishes odometry data but not TF transforms. You need to broadcast the odom→base_link transform:

```bash
# Option 1: Use robot_localization (recommended)
# It will publish both /odom and odom→base_link transform

# Option 2: Use robot_state_publisher with URDF
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat robot.urdf)"

# Option 3: Static transform for testing only
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom base_link
```

### Integration with nav2

```bash
# Configure nav2 to use /odom_raw or filtered /odom
# In your nav2_params.yaml:
# controller_server:
#   ros__parameters:
#     odom_topic: "/odom"  # or "/odom_raw" if not using EKF
```

## Adding Missing CAN Frames (0x312, 0x313)

The ESP32 currently only sends frames 0x310 (position) and 0x311 (distance). To enable full functionality including forward distance tracking and IMU orientation:

### Add to ESP32 firmware

In your ESP32 code (e.g., `odoodoo.ino`), locate the main loop where CAN frames are sent (typically in the "every 10ms" block), and add:

```cpp
// 0x312: Forward distance tracking
uint8_t forward[8] = {};
putFloat(forward + 0, xyEncoder.length);           // Total forward distance
putFloat(forward + 4, xyEncoder.currentLength);    // Current segment distance
twai.send(0x312, forward, 8);

// 0x313: IMU orientation data
uint8_t attitude[8] = {};
putFloat(attitude + 0, imu.yaw);                   // Yaw angle (0-360°)
putFloat(attitude + 4, static_cast<float>(imu.circle));  // Full rotation count
twai.send(0x313, attitude, 8);
```

**Note:** This ROS2 node already has full support for these frames. Once you update the ESP32 firmware, the `/imu` topic will automatically start publishing orientation data.

## Next Steps

### Current Status
1. ✅ Package created and renamed to `can_fusion_odom`
2. ✅ Supports all 4 CAN frame types (0x310-0x313)
3. ✅ Clean topic naming without prefixes
4. ✅ Automatic unit conversion (mm → m, deg → rad)

### TODO
1. ⏳ Build and test with current frames (0x310, 0x311)
2. ⏳ Add frames 0x312, 0x313 to ESP32 firmware
3. ⏳ Implement velocity calculation from position changes
4. ⏳ Add TF transform broadcasting (odom → base_link)
5. ⏳ Create example robot_localization EKF configuration
6. ⏳ Integrate with nav2 stack for autonomous navigation
7. ⏳ Add RViz2 configuration file for visualization

## Package History

### Renamed from odoodoo_ros2 (December 2024)

This package was renamed from `odoodoo_ros2` to `can_fusion_odom` for improved clarity and following ROS2 naming conventions.

**Why the rename?**
- **can_fusion_odom** clearly describes what the package does: CAN-based sensor fusion odometry
- **Removed topic prefixes** (`/odoodoo/*` → `/`) follows ROS2 best practices for namespace management
- **`/odom_raw`** naming convention is standard for unfiltered odometry data (filtered output from EKF uses `/odom`)

**Package Changes:**
| Component | Old Name | New Name |
|-----------|----------|----------|
| Package | `odoodoo_ros2` | `can_fusion_odom` |
| Node | `odoodoo_node` | `can_fusion_odom_node` |
| Executable | `odoodoo_node` | `can_fusion_odom_node` |

**Topic Changes:**
| Old Topic | New Topic | Reason |
|-----------|-----------|--------|
| `/odoodoo/pose` | `/pose` | Cleaner namespace |
| `/odoodoo/odom` | `/odom_raw` | Standard convention for raw odometry |
| `/odoodoo/distance` | `/distance` | Cleaner namespace |
| `/odoodoo/imu` | `/imu` | Cleaner namespace |

**Migration Guide:**

If you're upgrading from the old `odoodoo_ros2` package:

```bash
# 1. Remove old build artifacts
cd ~/ros2_ws
rm -rf build/ install/ log/

# 2. Remove old package
rm -rf src/odoodoo_ros2

# 3. Add new package
cp -r /path/to/can_fusion_odom src/

# 4. Build new package
colcon build --packages-select can_fusion_odom
source install/setup.bash

# 5. Update your launch files and scripts:
#    - Change package name: odoodoo_ros2 → can_fusion_odom
#    - Change node name: odoodoo_node → can_fusion_odom_node
#    - Update topic names:
#      - /odoodoo/pose → /pose
#      - /odoodoo/odom → /odom_raw
#      - /odoodoo/distance → /distance
#      - /odoodoo/imu → /imu
```

---

## Quick Reference

### Common Commands

```bash
# Setup CAN interface
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up

# Launch node
ros2 launch can_fusion_odom can_fusion_odom.launch.py

# Monitor topics
ros2 topic echo /pose
ros2 topic echo /odom_raw
ros2 topic hz /pose

# Check CAN traffic
candump can0

# List all topics
ros2 topic list

# Check node status
ros2 node list
ros2 node info /can_fusion_odom
```

### File Locations

- **Node**: `can_fusion_odom/can_fusion_odom_node.py`
- **Launch**: `launch/can_fusion_odom.launch.py`
- **Config**: `config/can_fusion_odom_params.yaml`
- **Build script**: `build.sh`
- **Test script**: `test_can_fusion_odom.sh`

### Support

For issues or questions:
- Check [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md) for complete ESP32 system documentation
- Check [SETUP_COMPLETE.md](SETUP_COMPLETE.md) for setup instructions
- Review troubleshooting section above

## License

MIT
