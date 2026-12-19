# Chassis Control Integration Guide

Complete guide for integrating can_fusion_odom with chassis_control for Option B architecture.

## Table of Contents
- [Architecture Overview](#architecture-overview)
- [Quick Start](#quick-start)
- [Integration Modes](#integration-modes)
- [Configuration](#configuration)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)

---

## Architecture Overview

```
┌────────────────────────────────────────────────────────────────┐
│                     Complete System Architecture                │
├────────────────────────────────────────────────────────────────┤
│                                                                 │
│  User Input:                                                    │
│    /cmd_vel (Twist) ← Nav2, teleop, or manual commands         │
│                                                                 │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  can_fusion_odom (ROS2 Node)                             │  │
│  ├──────────────────────────────────────────────────────────┤  │
│  │  • Reads encoder/IMU from ESP32 (can0)                   │  │
│  │  • Calculates current velocity (feedback)                │  │
│  │  • PID control loop (setpoint vs feedback)               │  │
│  │  • Outputs velocity commands                             │  │
│  └──────────────────────────────────────────────────────────┘  │
│                          ↓                                      │
│              /chassis/cmd_vel (Twist)                          │
│                          ↓                                      │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  chassis_control (C++ Application)                       │  │
│  ├──────────────────────────────────────────────────────────┤  │
│  │  • Subscribes to /chassis/cmd_vel                        │  │
│  │  • Mecanum kinematics (vx, vy, wz → 4 wheels)           │  │
│  │  • DM protocol speed commands                            │  │
│  │  • Sends to 4x DM drives via can1                        │  │
│  └──────────────────────────────────────────────────────────┘  │
│                          ↓ can1 (990 kbit/s)                   │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  4x DM3519/DM3520 Motor Drives                           │  │
│  └──────────────────────────────────────────────────────────┘  │
│                                                                 │
│  Sensor Feedback (can0):                                        │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  ESP32 (can0, 500 kbit/s)                                │  │
│  ├──────────────────────────────────────────────────────────┤  │
│  │  • 2x Encoders (死轮)                                     │  │
│  │  • HWT901B IMU                                           │  │
│  │  • CAN frames: 0x310 (pos), 0x311 (dist), 0x313 (imu)  │  │
│  └──────────────────────────────────────────────────────────┘  │
│                          ↑                                      │
│              Reads via can0 (closed loop)                      │
│                                                                 │
└────────────────────────────────────────────────────────────────┘
```

### CAN Bus Assignment

| Bus | Purpose | Controller | Bitrate | Devices |
|-----|---------|------------|---------|---------|
| **can0** | Sensors | can_fusion_odom | 500 kbit/s | ESP32 (encoders + IMU) |
| **can1** | Motors | chassis_control | 990 kbit/s | 4x DM3519/DM3520 drives |

**⚠️ CRITICAL**: Never send motor commands to can0 or sensor commands to can1!

---

## Quick Start

### 1. Build the Package

```bash
cd ~/ros2_ws
colcon build --packages-select can_fusion_odom
source install/setup.bash
```

### 2. Setup CAN Interfaces

```bash
# can0 for ESP32 (sensors) - 500 kbit/s
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up

# can1 for chassis (motors) - already handled by systemd
systemctl status canbus-can1.service
```

### 3. Verify Hardware

```bash
# Check can0 (ESP32)
candump can0
# Should see: 310, 311, 313

# Check can1 (chassis)
cd ../chassis_control
./chassis_ctl check --iface can1
# Should show all 4 drives
```

### 4. Launch Integration

```bash
# Test mode (control disabled)
ros2 launch can_fusion_odom chassis_integration.launch.py

# Active mode (control enabled)
ros2 launch can_fusion_odom chassis_integration.launch.py \
    enable_control:=true
```

### 5. Test with Commands

```bash
# Manual command
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.2}" -r 10

# Or use keyboard teleop
sudo apt install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## Integration Modes

### Option 1: ROS2 Topic (Recommended)

**Flow:** `can_fusion_odom` → `/chassis/cmd_vel` → wrapper → `chassis_control`

**Pros:**
- ✅ Clean ROS2 integration
- ✅ Easy to debug with `ros2 topic echo`
- ✅ Works with rosbag recording
- ✅ Compatible with ROS2 tools

**Cons:**
- ❌ Requires ROS2 wrapper for chassis_control
- ❌ Slightly higher latency (~1-2ms)

**Setup:**
1. Create ROS2 wrapper for chassis_control
2. Set `integration_mode: "ros_topic"` in config

### Option 2: UDP Socket

**Flow:** `can_fusion_odom` → UDP → `chassis_control`

**Pros:**
- ✅ Lower latency
- ✅ No ROS overhead
- ✅ Simpler integration

**Cons:**
- ❌ Requires modifying chassis_control C++ code
- ❌ Harder to debug
- ❌ No rosbag recording

**Setup:**
1. Add UDP receiver to chassis_control
2. Set `integration_mode: "udp"` in config

---

## Configuration

### Edit `config/chassis_integration_params.yaml`

```yaml
can_fusion_odom_node:
  ros__parameters:
    # Sensor CAN bus (ESP32 on can0, NOT can1!)
    can_interface: "can0"
    can_bitrate: 500000
    
    # PID tuning
    pid:
      linear:
        kp: 1.0      # Increase for faster response
        ki: 0.1      # Increase to eliminate steady-state error
        kd: 0.05     # Increase to reduce overshoot
      angular:
        kp: 1.5
        ki: 0.1
        kd: 0.1
      max_linear_velocity: 0.3   # m/s (conservative)
      max_angular_velocity: 1.0  # rad/s
      enable_control: false       # Safety: disabled by default
    
    # Chassis integration
    chassis:
      integration_mode: "ros_topic"  # or "udp"
      cmd_topic: "/chassis/cmd_vel"
      udp_host: "127.0.0.1"
      udp_port: 9001
```

### Dynamic Parameter Updates

```bash
# Update PID gains on the fly
ros2 param set /can_fusion_odom pid.linear.kp 1.5
ros2 param set /can_fusion_odom pid.linear.ki 0.2
ros2 param set /can_fusion_odom pid.angular.kp 2.0

# Enable/disable control
ros2 param set /can_fusion_odom pid.enable_control true
```

---

## Testing

### Test 1: Odometry Only (No Motors)

```bash
# Launch with control disabled
ros2 launch can_fusion_odom chassis_integration.launch.py \
    enable_control:=false

# Check odometry topics
ros2 topic list | grep -E "/(pose|odom)"
ros2 topic echo /odom_raw
ros2 topic hz /pose  # Should be ~100 Hz
```

### Test 2: PID with Manual Commands

```bash
# Enable control
ros2 launch can_fusion_odom chassis_integration.launch.py \
    enable_control:=true

# Send test command
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.1}" -r 10

# Monitor PID performance
ros2 topic echo /pid/linear_error
ros2 topic echo /pid/angular_error

# Check chassis command output
ros2 topic echo /chassis/cmd_vel
```

### Test 3: Full System with Teleoperation

```bash
# Terminal 1: Launch integration
ros2 launch can_fusion_odom chassis_integration.launch.py \
    enable_control:=true

# Terminal 2: Keyboard control
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Controls:
#   i - Forward    , - Backward
#   j - Turn left  l - Turn right
#   k - Stop       q/z - Speed up/down
```

---

## PID Tuning

### Step-by-Step Process

#### 1. Start with P-only Control

```bash
ros2 param set /can_fusion_odom pid.linear.kp 0.5
ros2 param set /can_fusion_odom pid.linear.ki 0.0
ros2 param set /can_fusion_odom pid.linear.kd 0.0

# Send test command
ros2 topic pub /cmd_vel geometry_msgs/Twist "linear: {x: 0.2}" -r 10

# Observe:
# - Too slow? Increase Kp
# - Oscillating? Decrease Kp
```

#### 2. Add Integral Term

```bash
ros2 param set /can_fusion_odom pid.linear.ki 0.05

# Observe:
# - Steady-state error eliminated? Good!
# - Overshoot increased? Reduce Ki
```

#### 3. Add Derivative Term

```bash
ros2 param set /can_fusion_odom pid.linear.kd 0.02

# Observe:
# - Overshoot reduced? Good!
# - Noisy/jittery? Reduce Kd
```

#### 4. Visualize Performance

```bash
# Plot in real-time
rqt_plot /cmd_vel/linear/x /odom_raw/twist/twist/linear/x /pid/linear_error
```

### Typical Gain Ranges

| Robot Size | Linear Kp | Linear Ki | Linear Kd | Angular Kp | Angular Ki | Angular Kd |
|------------|-----------|-----------|-----------|------------|------------|------------|
| Small (< 5kg) | 0.5-2.0 | 0.05-0.2 | 0.01-0.1 | 1.0-3.0 | 0.05-0.3 | 0.05-0.2 |
| Medium (5-20kg) | 1.0-3.0 | 0.1-0.5 | 0.05-0.2 | 1.5-4.0 | 0.1-0.5 | 0.1-0.3 |
| Large (> 20kg) | 2.0-5.0 | 0.2-1.0 | 0.1-0.5 | 2.0-6.0 | 0.2-1.0 | 0.2-0.5 |

---

## ROS2 Wrapper Implementation

You need a bridge between ROS2 and chassis_control. Two options:

### Option A: Python Wrapper (Quick Start)

Use the provided `scripts/chassis_control_wrapper.py`:

```bash
python3 scripts/chassis_control_wrapper.py
```

This subscribes to `/chassis/cmd_vel` and forwards via UDP to chassis_control.

### Option B: C++ ROS2 Node (Recommended)

Create a proper C++ ROS2 node that links with chassis_control library:

```cpp
// chassis_control_ros2_node.cpp
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "mecanum_chassis/chassis_controller.hpp"

class ChassisControlROS2 : public rclcpp::Node {
public:
    ChassisControlROS2() : Node("chassis_control_ros2") {
        // Initialize chassis_control
        chassis_ = std::make_unique<ChassisController>("can1");
        
        // Subscribe to velocity commands
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/chassis/cmd_vel", 10,
            std::bind(&ChassisControlROS2::cmdCallback, this, std::placeholders::_1));
    }
    
private:
    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        chassis_->setVelocity(msg->linear.x, msg->linear.y, msg->angular.z);
    }
    
    std::unique_ptr<ChassisController> chassis_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
};
```

---

## Troubleshooting

### No Odometry Data

```bash
# Check can0 is up
ip link show can0

# Check CAN traffic from ESP32
candump can0
# Should see: 310, 311, 313

# Check ROS2 node
ros2 node list | grep can_fusion
ros2 topic hz /pose
```

**Solution:** Restart can0 or check ESP32 power.

### Motors Not Responding

```bash
# Check chassis_control
ps aux | grep chassis_ctl

# Check /chassis/cmd_vel
ros2 topic hz /chassis/cmd_vel

# Check can1 traffic
candump can1
```

**Solution:** Verify chassis_control is running and wrapper is forwarding commands.

### PID Not Working

```bash
# Check control is enabled
ros2 param get /can_fusion_odom pid.enable_control

# Check velocity feedback
ros2 topic echo /odom_raw/twist/twist

# Check PID errors
ros2 topic echo /pid/linear_error
```

**Solution:** Enable control or check encoder feedback rate.

### High PID Errors

```bash
# Monitor errors
rqt_plot /pid/linear_error /pid/angular_error
```

**Solutions:**
- Error too large → Increase Kp
- Oscillating → Decrease Kp or increase Kd
- Steady-state error → Increase Ki

### CAN Bus Issues

```bash
# Reset can0 (ESP32)
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 sample-point 0.8
sudo ip link set can0 up

# Reset can1 (chassis)
sudo systemctl restart canbus-can1.service
```

---

## Safety Checklist

- [ ] can0 and can1 properly isolated (no cross-talk)
- [ ] Command timeout tested (stops after 1 second)
- [ ] Emergency stop button connected to motor power
- [ ] PID gains tuned conservatively
- [ ] Maximum velocities limited in config
- [ ] Tested with wheels off ground first
- [ ] Ctrl-C stops all motors

---

## Published Topics

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/pose` | geometry_msgs/Pose2D | 100 Hz | 2D pose from encoders |
| `/odom_raw` | nav_msgs/Odometry | 100 Hz | Raw odometry with velocity |
| `/distance` | std_msgs/Float32MultiArray | 100 Hz | Distance traveled |
| `/imu` | sensor_msgs/Imu | 100 Hz | IMU orientation |
| `/pid/linear_error` | std_msgs/Float32 | 50 Hz | Linear velocity error |
| `/pid/angular_error` | std_msgs/Float32 | 50 Hz | Angular velocity error |
| `/chassis/cmd_vel` | geometry_msgs/Twist | 50 Hz | Commands to chassis |

---

## Next Steps

1. ✅ Build and install package
2. ⏳ Create ROS2 wrapper for chassis_control (or enable UDP mode)
3. ⏳ Test odometry without motors
4. ⏳ Test PID with manual commands
5. ⏳ Tune PID gains for your robot
6. ⏳ Integrate with Nav2 for autonomous navigation

---

## References

- [README.md](README.md) - Main package documentation
- [../chassis_control/README.md](../chassis_control/README.md) - Chassis control docs
- [../chassis_control/CLAUDE.md](../chassis_control/CLAUDE.md) - CAN1 hard rules

**Need help?** Check the troubleshooting section or consult chassis_control documentation.
