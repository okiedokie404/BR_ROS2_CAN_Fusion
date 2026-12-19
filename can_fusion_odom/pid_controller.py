#!/usr/bin/env python3
"""
PID Controller for velocity control
Supports dynamic parameter adjustment via ROS2
"""

import time


class PIDController:
    """
    PID controller with anti-windup and output limiting.

    Fixes vs. initial version:
    - integral_max is auto-computed as output_range/ki so the integral term
      alone can never saturate the output (issue #6).
    - Derivative is computed on the measurement by default, eliminating
      kick on setpoint steps (issue #8).
    - Conditional anti-windup: integration pauses when the proportional
      output is already saturated in the same direction as the error.
    """

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, output_min=-1.0, output_max=1.0,
                 derivative_on_measurement=True):
        """
        Args:
            kp, ki, kd: PID gains
            output_min, output_max: Output clamp limits
            derivative_on_measurement: If True (default), compute derivative on
                the measurement signal to avoid derivative kick on setpoint steps.
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.derivative_on_measurement = derivative_on_measurement

        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.integral = 0.0
        self.prev_time = None

        self._update_integral_max()

    def _update_integral_max(self):
        """Cap integral so ki*integral can never exceed the output range alone."""
        half_range = abs(self.output_max - self.output_min) / 2.0
        if self.ki > 1e-9:
            self.integral_max = half_range / self.ki
        else:
            self.integral_max = 1e6  # effectively unlimited when ki ≈ 0

    def update(self, setpoint, measurement, current_time=None):
        """
        Compute PID output.

        Args:
            setpoint:     Desired value.
            measurement:  Current measured value.
            current_time: Time in seconds; uses time.time() if None.

        Returns:
            Output clamped to [output_min, output_max].
        """
        if current_time is None:
            current_time = time.time()

        error = setpoint - measurement

        if self.prev_time is None:
            dt = 0.01
        else:
            dt = current_time - self.prev_time
            if dt <= 0.0:
                dt = 0.001

        p_term = self.kp * error

        # Conditional anti-windup: skip integration when the proportional output
        # is already at a limit and the error would push it further over.
        at_max = p_term >= self.output_max
        at_min = p_term <= self.output_min
        if not (at_max and error > 0) and not (at_min and error < 0):
            self.integral += error * dt
        self.integral = max(min(self.integral, self.integral_max), -self.integral_max)
        i_term = self.ki * self.integral

        # Derivative on measurement avoids kick when the setpoint steps.
        # Derivative on error preserves kick — useful when the plant is very slow.
        if dt > 0:
            if self.derivative_on_measurement:
                d_term = self.kd * (-(measurement - self.prev_measurement) / dt)
            else:
                d_term = self.kd * ((error - self.prev_error) / dt)
        else:
            d_term = 0.0

        output = p_term + i_term + d_term
        output = max(min(output, self.output_max), self.output_min)

        self.prev_error = error
        self.prev_measurement = measurement
        self.prev_time = current_time

        return output

    def reset(self):
        """Reset PID state."""
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.integral = 0.0
        self.prev_time = None

    def set_gains(self, kp=None, ki=None, kd=None):
        """Update PID gains and recompute integral_max."""
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd
        self._update_integral_max()

    def set_output_limits(self, output_min, output_max):
        """Update output limits and recompute integral_max."""
        self.output_min = output_min
        self.output_max = output_max
        self._update_integral_max()


class DualPIDController:
    """
    Dual PID controller for differential drive robots.
    Separate PIDs for linear (forward) and angular (rotation) velocity.
    """

    def __init__(self,
                 linear_kp=1.0, linear_ki=0.0, linear_kd=0.0,
                 angular_kp=1.0, angular_ki=0.0, angular_kd=0.0,
                 max_linear_velocity=1.0, max_angular_velocity=2.0):
        self.linear_pid = PIDController(
            kp=linear_kp, ki=linear_ki, kd=linear_kd,
            output_min=-max_linear_velocity, output_max=max_linear_velocity
        )
        self.angular_pid = PIDController(
            kp=angular_kp, ki=angular_ki, kd=angular_kd,
            output_min=-max_angular_velocity, output_max=max_angular_velocity
        )

    def update(self, linear_setpoint, linear_measurement,
               angular_setpoint, angular_measurement, current_time=None):
        """Update both PIDs. Returns (linear_output, angular_output)."""
        linear_output = self.linear_pid.update(
            linear_setpoint, linear_measurement, current_time)
        angular_output = self.angular_pid.update(
            angular_setpoint, angular_measurement, current_time)
        return linear_output, angular_output

    def reset(self):
        self.linear_pid.reset()
        self.angular_pid.reset()

    def set_linear_gains(self, kp=None, ki=None, kd=None):
        self.linear_pid.set_gains(kp, ki, kd)

    def set_angular_gains(self, kp=None, ki=None, kd=None):
        self.angular_pid.set_gains(kp, ki, kd)

