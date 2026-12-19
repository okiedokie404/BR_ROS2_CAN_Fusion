#!/usr/bin/env python3
"""
PID Controller for velocity control
Supports dynamic parameter adjustment via ROS2
"""

import time


class PIDController:
    """
    PID Controller with anti-windup and output limiting
    """
    def __init__(self, kp=0.0, ki=0.0, kd=0.0, output_min=-1.0, output_max=1.0):
        """
        Initialize PID controller

        Args:
            kp: Proportional gain
            ki: Integral gain
            kd: Derivative gain
            output_min: Minimum output value
            output_max: Maximum output value
        """
        # Gains
        self.kp = kp
        self.ki = ki
        self.kd = kd

        # Output limits
        self.output_min = output_min
        self.output_max = output_max

        # State variables
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = None

        # Anti-windup
        self.integral_max = 100.0  # Prevent integral windup

    def update(self, setpoint, measurement, current_time=None):
        """
        Calculate PID output

        Args:
            setpoint: Desired value
            measurement: Current measured value
            current_time: Current time (seconds), uses time.time() if None

        Returns:
            PID output (clamped to output limits)
        """
        if current_time is None:
            current_time = time.time()

        # Calculate error
        error = setpoint - measurement

        # Calculate dt
        if self.prev_time is None:
            dt = 0.01  # Default to 10ms for first iteration
        else:
            dt = current_time - self.prev_time
            if dt <= 0.0:
                dt = 0.001  # Minimum dt to avoid division by zero

        # Proportional term
        p_term = self.kp * error

        # Integral term with anti-windup
        self.integral += error * dt
        # Clamp integral to prevent windup
        self.integral = max(min(self.integral, self.integral_max), -self.integral_max)
        i_term = self.ki * self.integral

        # Derivative term
        if dt > 0:
            derivative = (error - self.prev_error) / dt
        else:
            derivative = 0.0
        d_term = self.kd * derivative

        # Calculate total output
        output = p_term + i_term + d_term

        # Clamp output
        output = max(min(output, self.output_max), self.output_min)

        # Save state for next iteration
        self.prev_error = error
        self.prev_time = current_time

        return output

    def reset(self):
        """Reset PID controller state"""
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = None

    def set_gains(self, kp=None, ki=None, kd=None):
        """Update PID gains"""
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd

    def set_output_limits(self, output_min, output_max):
        """Update output limits"""
        self.output_min = output_min
        self.output_max = output_max


class DualPIDController:
    """
    Dual PID controller for differential drive robots
    Separate PIDs for linear (forward) and angular (rotation) velocity
    """
    def __init__(self,
                 linear_kp=1.0, linear_ki=0.0, linear_kd=0.0,
                 angular_kp=1.0, angular_ki=0.0, angular_kd=0.0,
                 max_linear_velocity=1.0, max_angular_velocity=2.0):
        """
        Initialize dual PID controllers

        Args:
            linear_kp, linear_ki, linear_kd: Linear velocity PID gains
            angular_kp, angular_ki, angular_kd: Angular velocity PID gains
            max_linear_velocity: Maximum linear velocity (m/s)
            max_angular_velocity: Maximum angular velocity (rad/s)
        """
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
        """
        Update both PIDs

        Returns:
            tuple: (linear_output, angular_output)
        """
        linear_output = self.linear_pid.update(linear_setpoint, linear_measurement, current_time)
        angular_output = self.angular_pid.update(angular_setpoint, angular_measurement, current_time)

        return linear_output, angular_output

    def reset(self):
        """Reset both PIDs"""
        self.linear_pid.reset()
        self.angular_pid.reset()

    def set_linear_gains(self, kp=None, ki=None, kd=None):
        """Update linear PID gains"""
        self.linear_pid.set_gains(kp, ki, kd)

    def set_angular_gains(self, kp=None, ki=None, kd=None):
        """Update angular PID gains"""
        self.angular_pid.set_gains(kp, ki, kd)
