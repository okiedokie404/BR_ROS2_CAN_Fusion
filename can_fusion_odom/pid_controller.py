#!/usr/bin/env python3
"""
PID Controller for velocity control (FIXED)
Supports dynamic parameter adjustment via ROS2

Fixes applied:
- Eliminate derivative spike on first update
- Bumpless transfer on Ki change
- Use time.monotonic() instead of time.time()
- Optional feedforward term
"""

import time


class PIDController:
    """
    PID controller with anti-windup, output limiting, and feedforward.

    Fixes:
    - First update sets prev_time/measurement without computing derivative
    - Ki changes scale integral to prevent bumps
    - Uses monotonic time
    - Optional feedforward (kff)
    """

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, kff=0.0,
                 output_min=-1.0, output_max=1.0,
                 derivative_on_measurement=True):
        """
        Args:
            kp, ki, kd: PID gains
            kff: Feedforward gain (output = kff*setpoint + PID)
            output_min, output_max: Output clamp limits
            derivative_on_measurement: If True (default), compute derivative on
                measurement to avoid kick on setpoint steps
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.kff = kff  # Feedforward gain
        self.output_min = output_min
        self.output_max = output_max
        self.derivative_on_measurement = derivative_on_measurement

        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.integral = 0.0
        self.prev_time = None

        self._update_integral_max()

    def _update_integral_max(self):
        """Cap integral so ki*integral can never exceed output range alone"""
        half_range = abs(self.output_max - self.output_min) / 2.0
        if self.ki > 1e-9:
            self.integral_max = half_range / self.ki
        else:
            self.integral_max = 1e6  # Unlimited when ki ≈ 0

    def update(self, setpoint, measurement, current_time=None):
        """
        Compute PID output.

        Args:
            setpoint:     Desired value
            measurement:  Current measured value
            current_time: Time in seconds (uses time.monotonic() if None)

        Returns:
            Output clamped to [output_min, output_max]
        """
        if current_time is None:
            current_time = time.monotonic()  # Use monotonic time

        error = setpoint - measurement

        # First update: initialize state without computing derivative
        if self.prev_time is None:
            self.prev_error = error
            self.prev_measurement = measurement
            self.prev_time = current_time
            # Return feedforward only (no integral or derivative spike)
            ff_term = self.kff * setpoint
            p_term = self.kp * error
            output = ff_term + p_term
            return max(min(output, self.output_max), self.output_min)

        dt = current_time - self.prev_time
        if dt <= 0.0:
            dt = 0.001

        # Feedforward term
        ff_term = self.kff * setpoint

        # Proportional term
        p_term = self.kp * error

        # Integral with conditional anti-windup
        at_max = p_term >= self.output_max
        at_min = p_term <= self.output_min
        if not (at_max and error > 0) and not (at_min and error < 0):
            self.integral += error * dt
        self.integral = max(min(self.integral, self.integral_max), -self.integral_max)
        i_term = self.ki * self.integral

        # Derivative term
        if dt > 0:
            if self.derivative_on_measurement:
                d_term = self.kd * (-(measurement - self.prev_measurement) / dt)
            else:
                d_term = self.kd * ((error - self.prev_error) / dt)
        else:
            d_term = 0.0

        output = ff_term + p_term + i_term + d_term
        output = max(min(output, self.output_max), self.output_min)

        self.prev_error = error
        self.prev_measurement = measurement
        self.prev_time = current_time

        return output

    def reset(self):
        """Reset PID state"""
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.integral = 0.0
        self.prev_time = None

    def set_gains(self, kp=None, ki=None, kd=None, kff=None):
        """
        Update PID gains with bumpless transfer on Ki change

        When Ki changes, scale integral to prevent output jump
        """
        if kp is not None:
            self.kp = kp

        if ki is not None:
            # Bumpless transfer: scale integral when Ki changes
            if self.ki > 1e-9 and ki > 1e-9:
                # Scale integral to maintain i_term = ki * integral
                i_term_before = self.ki * self.integral
                self.ki = ki
                self.integral = i_term_before / self.ki
            else:
                self.ki = ki
            self._update_integral_max()

        if kd is not None:
            self.kd = kd

        if kff is not None:
            self.kff = kff

    def set_output_limits(self, output_min, output_max):
        """Update output limits and recompute integral_max"""
        self.output_min = output_min
        self.output_max = output_max
        self._update_integral_max()


class DualPIDController:
    """
    Dual PID controller for differential drive robots
    Separate PIDs for linear and angular velocity
    """

    def __init__(self,
                 linear_kp=1.0, linear_ki=0.0, linear_kd=0.0, linear_kff=0.0,
                 angular_kp=1.0, angular_ki=0.0, angular_kd=0.0, angular_kff=0.0,
                 max_linear_velocity=1.0, max_angular_velocity=2.0):
        self.linear_pid = PIDController(
            kp=linear_kp, ki=linear_ki, kd=linear_kd, kff=linear_kff,
            output_min=-max_linear_velocity, output_max=max_linear_velocity
        )
        self.angular_pid = PIDController(
            kp=angular_kp, ki=angular_ki, kd=angular_kd, kff=angular_kff,
            output_min=-max_angular_velocity, output_max=max_angular_velocity
        )

    def update(self, linear_setpoint, linear_measurement,
               angular_setpoint, angular_measurement, current_time=None):
        """Update both PIDs. Returns (linear_output, angular_output)"""
        linear_output = self.linear_pid.update(
            linear_setpoint, linear_measurement, current_time)
        angular_output = self.angular_pid.update(
            angular_setpoint, angular_measurement, current_time)
        return linear_output, angular_output

    def reset(self):
        """Reset both PIDs"""
        self.linear_pid.reset()
        self.angular_pid.reset()

    def set_linear_gains(self, kp=None, ki=None, kd=None, kff=None):
        """Update linear PID gains"""
        self.linear_pid.set_gains(kp, ki, kd, kff)

    def set_angular_gains(self, kp=None, ki=None, kd=None, kff=None):
        """Update angular PID gains"""
        self.angular_pid.set_gains(kp, ki, kd, kff)
