# can_fusion_odom — Bug Fixes & Issue Log

**Date:** 2026-12-19  
**Scope:** `mecanum_odom_pid_node.py`, `dm_protocol.py`, `pid_controller.py`  
**Reference:** Cross-checked against `chassis_control` (C++ reference implementation in `../chassis_control/`)

---

## Summary

| # | Priority | File | Status |
|---|---|---|---|
| 1 | High | `launch/`, `mecanum_odom_pid_node.py` | ✅ Confirmed OK — no change needed |
| 2 | High | `mecanum_odom_pid_node.py` | ✅ Fixed |
| 3 | High | `dm_protocol.py` | ✅ Fixed |
| 4 | High | `dm_protocol.py`, `mecanum_odom_pid_node.py` | ✅ Fixed |
| 5 | High | `dm_protocol.py` | ✅ Fixed |
| 6 | Medium | `pid_controller.py` | ✅ Fixed |
| 7 | Medium | `mecanum_odom_pid_node.py` | ✅ Fixed |
| 8 | Medium | `pid_controller.py` | ✅ Fixed |
| 9 | Medium | `dm_protocol.py` | ✅ Fixed |

---

## High Priority

### Issue 1 — `enable_control` parameter mapping
**File:** `launch/mecanum_odom_pid.launch.py`, `mecanum_odom_pid_node.py`  
**Status:** ✅ Confirmed OK — no code change needed.

The launch file already maps `enable_control:=true` → `pid.enable_control` correctly (line 56), and the node declares the same name. The node logs `PID Control: ENABLED` / `DISABLED` on startup — verify this in the terminal when launching.

---

### Issue 2 — `cmd_vel` relative topic name
**File:** `mecanum_odom_pid_node.py` line 167  
**Problem:** Subscribing with the relative name `"cmd_vel"` resolves to `/<namespace>/cmd_vel` when the node runs under a ROS2 namespace, so publishing to the absolute `/cmd_vel` gets no response.  
**Fix:** Changed to the absolute topic name `"/cmd_vel"`.

```python
# Before
self.create_subscription(Twist, "cmd_vel", ...)

# After
self.create_subscription(Twist, "/cmd_vel", ...)
```

---

### Issue 3 — `enable_all()` zero delay between clear-error and enable
**File:** `dm_protocol.py` — `DMMotorController.enable_all()`  
**Problem:** Clear-error (0xFB) and enable (0xFC) were sent back-to-back with no delay. If a drive has a latched `0xD` comm-lost fault, it accepts the enable frame but immediately drops back into the fault state before it has processed the clear. The C++ version (`chassis_control/src/chassis_controller.cpp`, `enableAndCheckStartup()`) waits 30 ms after clear-error and 100 ms after enable.  
**Fix:** Added `time.sleep(0.05)` between clear-error and enable, then `time.sleep(0.10)` after all enables to allow drives to transition.

```python
def enable_all(self):
    for motor_id in self.motor_ids:
        self.bus.send(DMProtocol.make_clear_error_frame(motor_id))
    time.sleep(0.05)   # 50 ms: let drives clear fault before enable
    for motor_id in self.motor_ids:
        self.bus.send(DMProtocol.make_enable_frame(motor_id))
    time.sleep(0.10)   # 100 ms: allow drives to report enabled state
    self.enabled = True
```

---

### Issue 4 — `decode_feedback()` unimplemented and wrong error byte
**File:** `dm_protocol.py` — `DMProtocol.decode_feedback()`; `mecanum_odom_pid_node.py`  
**Problem (protocol):** The old implementation returned all-zero position/velocity/torque. Additionally, error was read from `msg.data[1]` — the C++ reference (`damiao.cpp`, `decodeFeedback()`) shows the correct layout: `error = data[0] >> 4`, not `data[1]`.  
**Problem (node):** The node never called `decode_feedback()` or read any can1 feedback at all.

**Fix — decode_feedback():** Implemented full fixed-point decode matching the C++ algorithm exactly:

| Field | Bytes | Bits | Decode |
|---|---|---|---|
| `motor_id` | `data[0] & 0x0F` | 4 | direct |
| `error` | `data[0] >> 4` | 4 | direct (was `data[1]` — corrected) |
| `position_rad` | `data[1:3]` | 16 | `fromFixed(raw, 65535, pmax)` |
| `velocity_rad_s` | upper 12 bits of `data[3:5]` | 12 | `fromFixed(raw, 4095, vmax)` |
| `torque_nm` | lower 12 bits of `data[4:6]` | 12 | `fromFixed(raw, 4095, tmax)` |
| `mos_temp_c` | `data[6]` | 8 | direct |
| `rotor_temp_c` | `data[7]` | 8 | direct |

`fromFixed(raw, max_raw, range) = (raw / max_raw) * 2 * range − range`

Default ranges match `chassis_control/config/chassis.yaml`: `pmax=12.5 rad`, `vmax=45.0 rad/s`, `tmax=8.0 Nm`.

**Fix — node:** Added `motor_controller.drain_feedback()` and `motor_controller.check_health()` at the top of `control_loop_callback()` (runs at 50 Hz). If a fault is latched the callback returns immediately.

---

### Issue 5 — Missing runtime protections
**File:** `dm_protocol.py` — `DMMotorController`  
**Problem:** The Python version had none of the safeguards present in the C++ `ChassisController`: no feedback timeout, no comm-lost (0xD) recovery, no consecutive send-failure latch, no BUS-OFF detection.

**Fixes added to `DMMotorController`:**

1. **`drain_feedback()`** — Non-blocking drain of all pending can1 frames each control cycle. Decodes feedback per motor and updates `_feedback_valid`, `_feedback`, `_feedback_time`. Detects BUS-OFF from python-can error frames (`msg.is_error_frame` + `arbitration_id & CAN_ERR_BUSOFF`).

2. **`check_health()`** — Called after `drain_feedback()` each cycle:
   - Feedback gap > `feedback_timeout_s` (500 ms) → fault latch
   - `error == 0x0D` (comm-lost) → send clear-error + enable, up to 3 attempts with 200 ms minimum between retries; 4th occurrence → fault latch
   - Any other non-zero/non-one error → fault latch
   - `consecutive_send_failures > 10` → fault latch

3. **`_latch_fault(reason)`** — Sets `fault_latched = True`, logs the reason, immediately sends zero-velocity frames to all motors.

4. **`send_velocities()`** — Counts consecutive CAN send failures (resets on any successful cycle). Returns immediately when `fault_latched` is set.

---

## Medium Priority

### Issue 6 — Integral windup limit too large
**File:** `pid_controller.py` — `PIDController.__init__()`  
**Problem:** `integral_max = 100.0` hardcoded. With `ki=0.1` and `output_max=1.0`, the integral term alone could reach ±10, ten times the output limit. Wheel stalls or slippage would saturate the integral and cause a surge when the obstruction cleared.  
**Fix:** `integral_max` is now auto-computed as `(output_range / 2) / ki`, so the integral contribution alone can never exceed the output range. Updated on every `set_gains()` and `set_output_limits()` call.

**Conditional anti-windup** was also added: integration is paused when the proportional output is already at a limit *and* the error would push it further over that limit. This prevents wind-up during sustained saturated conditions (e.g. hitting a wall).

```python
def _update_integral_max(self):
    half_range = abs(self.output_max - self.output_min) / 2.0
    self.integral_max = half_range / self.ki if self.ki > 1e-9 else 1e6
```

---

### Issue 7 — No feedforward (pure feedback design)
**File:** `mecanum_odom_pid_node.py` — `control_loop_callback()`  
**Problem:** The PID output was passed directly as the chassis target velocity. The robot's steady-state speed depended entirely on the integral term to eliminate error, causing slow response and susceptibility to oscillation.  
**Fix:** PID output is now treated as a *correction* added on top of the feedforward `cmd_vel`:

```python
# Before — pure feedback
vx_output = self.pid_vx.update(self.cmd_vx, self.current_vx, t)
wheel_vels = kinematics.inverse_kinematics(vx_output, vy_output, wz_output)

# After — feedforward + feedback correction
vx_correction = self.pid_vx.update(self.cmd_vx, self.current_vx, t)
target_vx = self.cmd_vx + vx_correction
wheel_vels = kinematics.inverse_kinematics(target_vx, target_vy, target_wz)
```

> **Re-tuning note:** With feedforward active, smaller `Kp` and `Ki` values are typical since the integral no longer needs to carry the full steady-state load. Start by halving the current gains and work up from there.

---

### Issue 8 — Derivative kick on setpoint steps
**File:** `pid_controller.py` — `PIDController.update()`  
**Problem:** Derivative was computed on the error signal `(error − prev_error) / dt`. When `/cmd_vel` sends a step change, the error jumps instantaneously, producing a large derivative spike in the motor commands (startup lurch or braking jolt).  
**Fix:** Default changed to **derivative on measurement** `−(measurement − prev_measurement) / dt`. The measurement changes smoothly regardless of setpoint steps, so there is no spike. The old error-derivative behaviour is still available via `derivative_on_measurement=False`.

```python
# New default (derivative on measurement — no kick)
PIDController(..., derivative_on_measurement=True)   # default

# Old behaviour (derivative on error — retains kick)
PIDController(..., derivative_on_measurement=False)
```

---

### Issue 9 — Shutdown sends only one zero-velocity frame
**File:** `dm_protocol.py` — `DMMotorController.close()`; `mecanum_odom_pid_node.py` — `shutdown()`  
**Problem:** `close()` sent one zero-velocity frame then immediately disabled the drives. The C++ `ChassisController::shutdown()` sends **three** zero-velocity frames with 10 ms between each before disabling, ensuring the drives receive and act on the stop command even under a momentarily busy CAN bus. The node's `shutdown()` also called `stop_all()` before `close()`, doubling up inconsistently.

**Fix — `DMMotorController.close()`:**
```python
def close(self):
    if self.enabled:
        for _ in range(3):
            for mid in self.motor_ids:
                self.bus.send(DMProtocol.make_speed_frame(mid, 0.0), timeout=0.001)
            time.sleep(0.01)   # 10 ms between each burst
        self.disable_all()
    self.bus.shutdown()
```

**Fix — `MecanumOdomPIDNode.shutdown()`:** Removed the separate `stop_all()` + `time.sleep(0.1)` and replaced with a single `motor_controller.close()` call. Also removed the `if self.control_enabled` guard — `close()` already skips the zero frames when `self.enabled` is False, so the CAN bus is always cleaned up regardless of whether control was enabled.

---

## Low Priority (Noted, Not Changed)

These are parameter differences between the Python and C++ versions. No code change was made; listed here for reference when tuning or unifying configs.

| Parameter | Python (`can_fusion_odom`) | C++ (`chassis_control`) | Action |
|---|---|---|---|
| `max_motor_speed` | 30.0 rad/s | VMAX 45.0 rad/s | 30 is intentionally conservative; raise if speed is insufficient |
| `cmd_vel` timeout | 1.0 s | 500 ms | Tighten to 0.5 s for safety-critical deployments |
| `can0` bitrate | `bitrate=500000` passed to python-can | not touched | Verify this matches the ESP32 firmware |
| `can1` bitrate | not passed (correct) | set by `canbus-can1.service` | Do **not** pass `bitrate=1000000`; the service sets explicit timing |
| `DualPIDController` | defined, unused | n/a | Dead code; remove if it causes confusion |

---

## On-Robot Verification Checklist

After deploying these fixes, run through the following before moving the robot:

```bash
# 1. Confirm PID control is enabled (check startup log)
ros2 launch can_fusion_odom mecanum_odom_pid.launch.py enable_control:=true
# Expect: "PID Control: ENABLED" and "Motors ENABLED" in log

# 2. Confirm /cmd_vel subscriber is present
ros2 topic info /cmd_vel -v
# Expect: mecanum_odom_pid_node listed as a subscriber

# 3. Confirm wheel speed frames appear on can1
candump can1
# Expect: 0x201 0x202 0x203 0x204 at ~50 Hz once a cmd_vel is sent

# 4. Confirm can1 is healthy
ip -details link show can1
# Expect: state UP, ERROR-ACTIVE, bitrate ~990000

# 5. Run C++ pre-flight check on drives
./chassis_ctl check --iface can1
# Expect: all 4 drives report CTRL_MODE=3, valid VMAX/TMAX/PMAX, TIMEOUT≈200ms
```
