# can_fusion_odom - Complete Usage Guide

Complete guide for setup, configuration, and usage of the mecanum chassis integration.

## Table of Contents

1. [System Overview](#system-overview)
2. [Hardware Setup](#hardware-setup)
3. [Installation](#installation)
4. [Quick Start](#quick-start)
5. [PID Tuning](#pid-tuning)
6. [Teleoperation](#teleoperation)
7. [ESP32 Integration](#esp32-integration)
8. [Troubleshooting](#troubleshooting)
9. [Advanced Topics](#advanced-topics)

---

## System Overview

### Architecture

```
┌────────────────────────────────────────────────────────┐
│  can0 (500k): ESP32 Sensor Bus                         │
│    ├─ Dual encoders → Position (0x310)                 │
│    └─ HWT901B IMU → Orientation (0x313)                │
└────────────────────────────────────────────────────────┘
                        ↓
┌────────────────────────────────────────────────────────┐
│  mecanum_odom_pid_node (ROS2)                          │
│    ├─ Read encoder/IMU feedback                        │
│    ├─ 3-axis PID control (vx, vy, wz)                 │
│    └─ Mecanum kinematics                               │
└────────────────────────────────────────────────────────┘
                        ↓
┌────────────────────────────────────────────────────────┐
│  can1 (990k): DM Motor Bus                             │
│    └─ 4x DM3519 drives → Mecanum wheels                │
└────────────────────────────────────────────────────────┘
```

### Three Operating Modes

**1. Odometry Only** - Passive sensing, no motor control
```bash
ros2 launch can_fusion_odom can_fusion_odom.launch.py
```

**2. Differential Drive + PID** - For 2-wheel robots
```bash
ros2 launch can_fusion_odom can_fusion_odom_pid.launch.py enable_control:=true
```

**3. Mecanum Chassis + PID** - For 4-wheel mecanum (your setup)
```bash
ros2 launch can_fusion_odom mecanum_odom_pid.launch.py enable_control:=true
```

---

## Hardware Setup

### CAN Interface Configuration

**can0** - ESP32 Sensor Bus:
```bash
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up
ip link show can0  # Verify: STATE UP, bitrate 500000
```

**can1** - DM Motor Bus (managed by systemd):
```bash
systemctl status canbus-can1.service  # Should be active
ip link show can1  # Verify: STATE UP, bitrate 990000
```

### Hardware Connections

**ESP32 → can0:**
- CAN TX: GPIO 22
- CAN RX: GPIO 21
- Transceiver: SN65HVD230

**DM Drives → can1:**
- 4x DM3519/DM3520 motors
- Motor IDs: 1 (FL), 2 (FR), 3 (RL), 4 (RR)
- CAN via Orange Pi pins 33 (TX) / 31 (RX)

### Chassis Specification

From `chassis_control/config/chassis.yaml`:
- **Wheels**: 4x mecanum, radius 0.075m
- **Geometry**: wheelbase 0.40m, track 0.35m
- **Motors**: DM3519, IDs [1, 2, 3, 4]
- **Directions**: [-1, 1, -1, 1]
- **Max Speed**: 30.0 rad/s

---

## Installation

### 1. Install Dependencies

```bash
# Install python-can
pip install python-can

# Or via apt
sudo apt install python3-can

# Install teleop (optional)
sudo apt install ros-humble-teleop-twist-keyboard
```

### 2. Build Package

```bash
cd ~/ros2_ws
colcon build --packages-select can_fusion_odom
source install/setup.bash
```

### 3. Verify Installation

```bash
# Check executables
ros2 pkg executables can_fusion_odom

# Should show:
# can_fusion_odom can_fusion_odom_node
# can_fusion_odom can_fusion_odom_pid_node
# can_fusion_odom mecanum_odom_pid_node
```

---

## Quick Start

### Step 1: Test Odometry (Safe Mode)

```bash
# Launch without motor control
ros2 launch can_fusion_odom mecanum_odom_pid.launch.py

# In another terminal, check topics
ros2 topic list
ros2 topic echo /odom_raw
ros2 topic hz /pose  # Should be ~100 Hz
```

**Verify:**
- ✓ Position updates when you move the robot manually
- ✓ Yaw changes when you rotate the robot
- ✓ No motor movement

### Step 2: Enable Motor Control

**⚠️ SAFETY: Wheels off the ground for first test!**

```bash
# Launch with control enabled
ros2 launch can_fusion_odom mecanum_odom_pid.launch.py enable_control:=true
```

### Step 3: Send Test Commands

```bash
# Forward at 0.2 m/s
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.2}" -r 10

# Stop (important!)
ros2 topic pub /cmd_vel geometry_msgs/Twist "{}" -1

# Strafe left at 0.2 m/s (mecanum!)
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {y: 0.2}" -r 10

# Rotate at 0.3 rad/s
ros2 topic pub /cmd_vel geometry_msgs/Twist "angular: {z: 0.3}" -r 10

# Combined motion
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  "linear: {x: 0.2, y: 0.1}, angular: {z: 0.2}" -r 10
```

### Step 4: Monitor Performance

```bash
# View velocity errors
ros2 topic echo /pid/vx_error
ros2 topic echo /pid/vy_error
ros2 topic echo /pid/wz_error

# View wheel speeds
ros2 topic echo /pid/wheel_speeds

# Plot errors in real-time
rqt_plot /pid/vx_error /pid/vy_error /pid/wz_error
```

---

## PID Tuning

### Understanding the Controllers

Three independent PID controllers:
- **vx**: Forward/backward velocity
- **vy**: Left/right strafe (mecanum specific!)
- **wz**: Rotational velocity

### Tuning Process

#### Step 1: Tune Each Axis Separately

**Forward/Backward (vx):**
```bash
# Send forward command
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.2}" -r 10

# Monitor error
ros2 topic echo /pid/vx_error

# Adjust gains
ros2 param set /mecanum_odom_pid pid.vx.kp 1.5
ros2 param set /mecanum_odom_pid pid.vx.ki 0.2
ros2 param set /mecanum_odom_pid pid.vx.kd 0.1
```

**Strafe (vy):**
```bash
# Send strafe command
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {y: 0.2}" -r 10

# Adjust gains (usually need higher than vx)
ros2 param set /mecanum_odom_pid pid.vy.kp 1.8
ros2 param set /mecanum_odom_pid pid.vy.ki 0.25
ros2 param set /mecanum_odom_pid pid.vy.kd 0.1
```

**Rotation (wz):**
```bash
# Send rotation command
ros2 topic pub /cmd_vel geometry_msgs/Twist "angular: {z: 0.5}" -r 10

# Adjust gains
ros2 param set /mecanum_odom_pid pid.wz.kp 2.0
ros2 param set /mecanum_odom_pid pid.wz.ki 0.15
ros2 param set /mecanum_odom_pid pid.wz.kd 0.15
```

#### Step 2: Fine-Tune with P-I-D Method

**Start with P-only:**
1. Set Ki=0, Kd=0
2. Increase Kp until slight oscillation
3. Reduce Kp to 60-70% of oscillation value

**Add I term:**
1. Gradually increase Ki
2. Eliminates steady-state error
3. Too much causes overshoot

**Add D term:**
1. Increase Kd to reduce overshoot
2. Too much amplifies noise

#### Step 3: Test Combined Motions

```bash
# Diagonal (forward + strafe)
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.2, y: 0.2}" -r 10

# Arc (forward + rotate)
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.3}, angular: {z: 0.5}" -r 10

# Full 3-DOF
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  "linear: {x: 0.2, y: 0.1}, angular: {z: 0.3}" -r 10
```

### Recommended Starting Gains

| Robot Weight | vx Kp | vx Ki | vx Kd | vy Kp | vy Ki | vy Kd | wz Kp | wz Ki | wz Kd |
|--------------|-------|-------|-------|-------|-------|-------|-------|-------|-------|
| Light (<20kg) | 0.8 | 0.1 | 0.05 | 1.0 | 0.15 | 0.05 | 1.5 | 0.1 | 0.1 |
| Medium (20-50kg) | 1.0 | 0.1 | 0.05 | 1.3 | 0.2 | 0.05 | 2.0 | 0.15 | 0.1 |
| Heavy (>50kg) | 1.5 | 0.15 | 0.1 | 2.0 | 0.25 | 0.1 | 2.5 | 0.2 | 0.15 |

**Mecanum Tuning Tips:**
- Strafe (vy) usually needs 20-50% higher gains than vx
- Increase Ki more for mecanum due to wheel slip
- Smooth floor: use lower gains
- Carpet/rough surface: use higher gains

### Save Your Tuned Gains

Edit `config/mecanum_odom_pid_params.yaml`:
```yaml
mecanum_odom_pid_node:
  ros__parameters:
    pid:
      vx: {kp: 1.2, ki: 0.15, kd: 0.08}
      vy: {kp: 1.6, ki: 0.22, kd: 0.08}
      wz: {kp: 2.2, ki: 0.18, kd: 0.12}
      enable_control: true
```

---

## Teleoperation

### Keyboard Control

```bash
# Terminal 1: Launch control
ros2 launch can_fusion_odom mecanum_odom_pid.launch.py enable_control:=true

# Terminal 2: Keyboard teleoperation
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Controls:**
- `i` - Forward
- `,` - Backward
- `j` - Turn left
- `l` - Turn right
- **`k` - Strafe left** (mecanum!)
- **`;` - Strafe right** (mecanum!)
- `u/o/m/.` - Diagonal motions
- `k` - Stop
- `q/z` - Increase/decrease speed

### Joystick Control

```bash
sudo apt install ros-humble-joy ros-humble-teleop-twist-joy

ros2 launch teleop_twist_joy teleop-launch.py joy_config:='xbox'
```

---

## ESP32 Integration

### CAN Protocol

**Position Data (0x310):**
- CAN ID: 0x310
- Data: x (float32), y (float32) in mm
- Rate: 100 Hz

**IMU Data (0x313):**
- CAN ID: 0x313
- Data: yaw (float32) degrees, circle count (float32)
- Rate: 100 Hz

### ESP32 Firmware Requirements

Your ESP32 firmware should send:

```cpp
// Every 10ms (100 Hz)
void sendCANData() {
  // Position
  uint8_t pos[8];
  putFloat(pos + 0, xyEncoder.x);  // mm
  putFloat(pos + 4, xyEncoder.y);  // mm
  twai.send(0x310, pos, 8);

  // IMU orientation
  uint8_t imu[8];
  putFloat(imu + 0, imu.yaw);  // degrees (0-360)
  putFloat(imu + 4, static_cast<float>(imu.circle));  // rotation count
  twai.send(0x313, imu, 8);
}
```

### Encoder Configuration

From INTEGRATION_GUIDE.md:
- Wheel diameter: 60mm
- Ticks per mm: 44.8
- Encoder 2 scale: -2 (direction inversion)
- Wheelbase: 85mm

### Testing ESP32 Connection

```bash
# Monitor raw CAN traffic
candump can0

# Should see:
# can0  310   [8]  XX XX XX XX XX XX XX XX  (position)
# can0  313   [8]  XX XX XX XX XX XX XX XX  (IMU)

# Check rate
candump can0 | grep 310 | pv -l -r > /dev/null
# Should show ~100 lines/second
```

---

## Troubleshooting

### No Motor Response

**Symptoms:** Motors don't move when sending /cmd_vel

**Check:**
```bash
# 1. Control enabled?
ros2 param get /mecanum_odom_pid pid.enable_control

# 2. Wheel speeds being sent?
ros2 topic echo /pid/wheel_speeds

# 3. CAN1 traffic?
candump can1 | grep -E "20[1-4]"

# 4. Motors enabled?
# Should see enable frames at startup

# 5. DM drives powered?
# Check 24V power supply
```

**Solution:**
```bash
# Enable control
ros2 param set /mecanum_odom_pid pid.enable_control true

# Restart node if needed
# Ctrl+C, then relaunch with enable_control:=true
```

### No Encoder Data

**Symptoms:** /odom_raw not updating, position stays at 0

**Check:**
```bash
# 1. CAN0 traffic?
candump can0 | grep 310

# 2. CAN0 interface up?
ip link show can0

# 3. ESP32 powered and running?
# Check serial output

# 4. Correct bitrate?
# ESP32: 500000, can0: 500000
```

**Solution:**
```bash
# Bring up can0
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up

# Check ESP32 firmware is running
# Reset ESP32 if needed
```

### Poor Velocity Tracking

**Symptoms:** Robot doesn't reach commanded velocity, oscillates, or has steady-state error

**Diagnose:**
```bash
# Monitor errors
rqt_plot /pid/vx_error /pid/vy_error /pid/wz_error

# Check actual vs commanded velocity
ros2 topic echo /cmd_vel &
ros2 topic echo /odom_raw/twist/twist
```

**Solutions:**

**If oscillating:**
- Reduce Kp by 20-30%
- Reduce or disable Kd

**If steady-state error:**
- Increase Ki gradually
- Check for mechanical binding

**If too slow to respond:**
- Increase Kp
- Check velocity feedback is updating

**If noisy/jittery:**
- Reduce Kd
- Add velocity filtering

### Wrong Motor Directions

**Symptoms:** Robot moves wrong direction or wheels spin incorrectly

**Fix motor directions:**
Edit `config/mecanum_odom_pid_params.yaml`:
```yaml
mecanum:
  motor_directions: [-1, 1, -1, 1]  # Try different combinations
```

**Expected behavior:**
- Forward → All wheels spin forward
- Strafe right → FL+RR forward, FR+RL backward
- Rotate CW → Left wheels forward, right wheels backward

### CAN Bus Errors

**ENOBUFS / Bus-Off:**
- Check 120Ω termination at both ends
- Verify CANH/CANL not crossed
- Check all devices powered
- Verify bitrate matches

**No ACK:**
- No devices responding on bus
- Check wiring and power
- Verify CAN IDs are correct

---

## Advanced Topics

### Configuration File

Edit `config/mecanum_odom_pid_params.yaml` for persistent settings:

```yaml
mecanum_odom_pid_node:
  ros__parameters:
    # CAN interfaces
    can0_interface: "can0"
    can1_interface: "can1"
    can0_bitrate: 500000

    # Chassis geometry
    mecanum:
      wheel_radius: 0.075
      wheelbase: 0.40
      track: 0.35
      motor_ids: [1, 2, 3, 4]
      motor_directions: [-1, 1, -1, 1]
      max_motor_speed: 30.0

    # PID gains (tune for your robot)
    pid:
      vx: {kp: 1.0, ki: 0.1, kd: 0.05}
      vy: {kp: 1.3, ki: 0.2, kd: 0.05}
      wz: {kp: 2.0, ki: 0.15, kd: 0.1}
      max_linear_velocity: 1.0
      max_angular_velocity: 2.0
      enable_control: false
```

### Integration with nav2

```bash
# Install nav2
sudo apt install ros-humble-navigation2

# Your odometry is compatible with nav2
# Use /odom_raw as odometry source
# Configure in nav2_params.yaml
```

### Published Topics Reference

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/pose` | geometry_msgs/Pose2D | 100 Hz | 2D pose (x, y, theta) |
| `/odom_raw` | nav_msgs/Odometry | 100 Hz | Full odometry with velocity |
| `/imu` | sensor_msgs/Imu | 100 Hz | IMU orientation |
| `/pid/vx_error` | std_msgs/Float32 | 50 Hz | Forward velocity error |
| `/pid/vy_error` | std_msgs/Float32 | 50 Hz | Strafe velocity error |
| `/pid/wz_error` | std_msgs/Float32 | 50 Hz | Angular velocity error |
| `/pid/wheel_speeds` | std_msgs/Float32MultiArray | 50 Hz | 4 wheel speeds (rad/s) |

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_vel` | geometry_msgs/Twist | Velocity commands (vx, vy, wz) |

### Safety Features

1. **Command Timeout**: Robot stops if no /cmd_vel for 1 second
2. **Velocity Limits**: Wheel speeds clamped to max_motor_speed
3. **Enable Flag**: Control disabled by default
4. **Clean Shutdown**: Motors stop and disable on Ctrl+C
5. **Watchdog**: Auto-disable on sustained errors
6. **Feedback Timeout Fault**: Motors zero and disable if any drive stops sending feedback for >500 ms
7. **Comm-Lost Recovery**: A drive that latches the 0xD comm-lost fault is automatically cleared and re-enabled (up to 3 attempts) before latching a chassis-wide fault
8. **CAN Failure Latch**: More than 10 consecutive CAN send failures, or a CAN BUS-OFF event, zeroes and disables all motors

> See [FIXES.md](FIXES.md) for the full list of fixes applied to this package.

---

## Summary

**You now have:**
- ✅ Accurate odometry from ESP32 encoders/IMU (can0)
- ✅ 3-axis PID velocity control with ROS2 parameters
- ✅ Mecanum kinematics with strafe capability
- ✅ Direct motor control via DM protocol (can1)
- ✅ Full ROS2 integration for nav2

**Next steps:**
1. Build and test odometry only
2. Enable control and tune PID gains
3. Test all motion types (forward, strafe, rotate, combined)
4. Integrate with nav2 for autonomous navigation

**Need help?** Check the main [README.md](README.md) or open an issue.
