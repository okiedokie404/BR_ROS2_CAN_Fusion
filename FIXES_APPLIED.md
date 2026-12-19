# Bug Fixes Applied - Summary

**Date:** 2024-12-19  
**Reference:** can_fusion_pid_fix_checklist.md

All critical and high-priority issues have been fixed.

---

## ✅ Fixed Issues

### 1. can_fusion_chassis_integration.py - Critical Fixes

#### ✅ Fixed: Velocity calculation with proper sign
- **Issue:** Linear velocity always positive (backward movement showed as positive)
- **Fix:** Rotate global velocity to body frame using yaw angle
```python
yaw_rad = math.radians(self.yaw)
vx_body =  vx_global * cos(yaw) + vy_global * sin(yaw)
vy_body = -vx_global * sin(yaw) + vy_global * cos(yaw)
```

#### ✅ Added: Velocity low-pass filter
- **Issue:** 100 Hz position differentiation creates noise
- **Fix:** EMA filter with configurable alpha parameter (default 0.3)
```python
self.current_linear_vel = alpha * raw + (1-alpha) * filtered
```

#### ✅ Added: Dynamic parameter callback
- **Issue:** `ros2 param set` did not update internal PID gains
- **Fix:** Registered `add_on_set_parameters_callback()` to handle live updates
- **Updates:** Kp, Ki, Kd, max velocities, enable_control flag

#### ✅ Fixed: PID reset on timeout
- **Issue:** Integral term persisted after command timeout
- **Fix:** Call `self.pid.reset()` when timeout detected

#### ✅ Fixed: CAN buffer clearing
- **Issue:** Single recv() call per timer caused frame buildup
- **Fix:** Loop up to 20 times to drain buffer completely

#### ✅ Fixed: Time source
- **Issue:** `time.time()` affected by NTP clock adjustments
- **Fix:** Changed to `time.monotonic()` throughout

---

### 2. pid_controller.py - Algorithm Fixes

#### ✅ Fixed: First update derivative spike
- **Issue:** First call computed huge d_term from prev_measurement=0
- **Fix:** Return early on first update (initialize state only, no derivative)

#### ✅ Added: Bumpless transfer on Ki change
- **Issue:** Changing Ki caused output jump
- **Fix:** Scale integral when Ki changes to maintain i_term value
```python
i_term_before = old_ki * integral
integral = i_term_before / new_ki
```

#### ✅ Added: Feedforward support
- **Issue:** Pure PID has startup lag
- **Fix:** Optional kff parameter: `output = kff*setpoint + PID`

#### ✅ Fixed: Time source
- **Fix:** Changed to `time.monotonic()`

---

### 3. chassis_integration.launch.py - Configuration Fixes

#### ✅ Fixed: Node name mismatch
- **Issue:** Launch used `name='can_fusion_odom'` but YAML had `can_fusion_odom_node:`
- **Result:** Entire YAML file ignored, used code defaults
- **Fix:** Changed node name to `can_fusion_odom_node` to match YAML

#### ✅ Fixed: Parameter override conflict
- **Issue:** Launch file dict overrode YAML values
- **Fix:** Removed conflicting parameter dictionary, YAML is now primary source

---

### 4. chassis_integration_params.yaml - Configuration Fixes

#### ✅ Added: velocity_filter_alpha parameter
- **Value:** 0.3 (recommended for 100 Hz data)
- **Range:** 0-1 (lower = more filtering)

#### ✅ Removed: Unused robot geometry parameters
- **Removed:** `robot.wheelbase`, `robot.wheel_diameter`
- **Reason:** Not used in chassis integration (dead wheel params, not DM drive params)

---

### 5. chassis_control_wrapper.py - Minor Fixes

#### ✅ Fixed: Time source
- **Fix:** Changed `time.time()` to `time.monotonic()`

#### ✅ Fixed: Exception handling
- **Fix:** Changed bare `except:` to `except Exception as e:`

---

## 📊 Testing Checklist

Before deploying, verify:

- [ ] Build succeeds: `colcon build --packages-select can_fusion_odom`
- [ ] Node name matches YAML: Check log shows correct parameter values
- [ ] Velocity has correct sign: Move robot backward, check `/odom_raw/twist`
- [ ] Dynamic params work: `ros2 param set /can_fusion_odom_node pid.linear.kp 1.5`
- [ ] PID resets on timeout: Stop sending /cmd_vel, motors should stop smoothly
- [ ] CAN buffer drains: No lag at high CAN traffic
- [ ] No derivative spike: First movement should be smooth
- [ ] Ki change is smooth: Adjust Ki while moving, no sudden jumps

---

## 🚀 Usage After Fixes

### Launch

```bash
# Launch with control disabled (testing)
ros2 launch can_fusion_odom chassis_integration.launch.py

# Launch with control enabled
ros2 launch can_fusion_odom chassis_integration.launch.py \
    config_file:=/path/to/custom_params.yaml
```

### Tune PID Dynamically

```bash
# Adjust gains while running
ros2 param set /can_fusion_odom_node pid.linear.kp 1.5
ros2 param set /can_fusion_odom_node pid.linear.ki 0.2
ros2 param set /can_fusion_odom_node pid.velocity_filter_alpha 0.4

# Enable/disable control
ros2 param set /can_fusion_odom_node pid.enable_control true
```

### Monitor

```bash
# Check velocity has correct sign
ros2 topic echo /odom_raw/twist/twist/linear/x

# Monitor PID errors
ros2 topic echo /pid/linear_error
rqt_plot /pid/linear_error /pid/angular_error
```

---

## ⚠️ Deprecation Warnings

The following files are for two-wheel differential drive with PWM motor control and are **incompatible** with the DM3519/DM3520 chassis_control system:

- `can_fusion_odom_pid_node.py` - Sends PWM commands via CAN 0x320
- `can_fusion_odom_pid_params.yaml` - PWM configuration
- `can_fusion_odom_pid.launch.py` - PWM launch file

**Do not use these files** with the chassis_control integration.

Only use:
- ✅ `can_fusion_chassis_integration.py`
- ✅ `chassis_integration_params.yaml`
- ✅ `chassis_integration.launch.py`

---

## 📝 Parameter Reference

### PID Gains (adjustable)
```yaml
pid.linear.kp: 1.0      # Proportional (increase for faster response)
pid.linear.ki: 0.1      # Integral (increase to eliminate steady-state error)
pid.linear.kd: 0.05     # Derivative (increase to reduce overshoot)
pid.angular.kp: 1.5
pid.angular.ki: 0.1
pid.angular.kd: 0.1
```

### Velocity Filter
```yaml
pid.velocity_filter_alpha: 0.3  # 0=max filtering, 1=no filtering
```

### Limits
```yaml
pid.max_linear_velocity: 0.3   # m/s
pid.max_angular_velocity: 1.0  # rad/s
```

---

## ✅ All Issues Resolved

| Issue | File | Status |
|-------|------|--------|
| Velocity always positive | can_fusion_chassis_integration.py | ✅ Fixed |
| No velocity filter | can_fusion_chassis_integration.py | ✅ Added |
| No dynamic params | can_fusion_chassis_integration.py | ✅ Added |
| No PID reset on timeout | can_fusion_chassis_integration.py | ✅ Fixed |
| CAN buffer buildup | can_fusion_chassis_integration.py | ✅ Fixed |
| time.time() issues | All .py files | ✅ Fixed |
| First derivative spike | pid_controller.py | ✅ Fixed |
| Ki change bump | pid_controller.py | ✅ Added bumpless |
| No feedforward | pid_controller.py | ✅ Added optional |
| Node name mismatch | chassis_integration.launch.py | ✅ Fixed |
| Param override conflict | chassis_integration.launch.py | ✅ Fixed |
| Missing filter param | chassis_integration_params.yaml | ✅ Added |
| Wrapper time.time() | chassis_control_wrapper.py | ✅ Fixed |

**Status: All critical issues resolved and ready for testing! 🎉**
