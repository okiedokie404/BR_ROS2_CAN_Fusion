#!/usr/bin/env python3
"""
Mecanum kinematics for 4-wheel chassis
Converts twist commands to individual wheel velocities
"""

import math


class MecanumKinematics:
    """
    4-wheel mecanum kinematics

    Wheel layout:
      FL ---- FR
       |      |
       |      |
      RL ---- RR

    Forward kinematics: wheel speeds → robot velocity
    Inverse kinematics: robot velocity → wheel speeds
    """

    def __init__(self, wheel_radius=0.075, wheelbase=0.40, track=0.35):
        """
        Args:
            wheel_radius: Wheel radius in meters
            wheelbase: Distance front-rear in meters
            track: Distance left-right in meters
        """
        self.wheel_radius = wheel_radius
        self.wheelbase = wheelbase
        self.track = track

        # Lx + Ly (half of wheelbase + track)
        self.lx_plus_ly = (wheelbase + track) / 2.0

    def inverse_kinematics(self, vx, vy, wz):
        """
        Convert robot velocity to wheel velocities

        Args:
            vx: Linear velocity forward (m/s)
            vy: Linear velocity left (m/s)
            wz: Angular velocity counter-clockwise (rad/s)

        Returns:
            tuple: (v_fl, v_fr, v_rl, v_rr) wheel velocities in rad/s
        """
        # Mecanum inverse kinematics:
        # v_fl = (vx - vy - wz * (lx + ly)) / r
        # v_fr = (vx + vy + wz * (lx + ly)) / r
        # v_rl = (vx + vy - wz * (lx + ly)) / r
        # v_rr = (vx - vy + wz * (lx + ly)) / r

        v_fl = (vx - vy - wz * self.lx_plus_ly) / self.wheel_radius
        v_fr = (vx + vy + wz * self.lx_plus_ly) / self.wheel_radius
        v_rl = (vx + vy - wz * self.lx_plus_ly) / self.wheel_radius
        v_rr = (vx - vy + wz * self.lx_plus_ly) / self.wheel_radius

        return (v_fl, v_fr, v_rl, v_rr)

    def forward_kinematics(self, v_fl, v_fr, v_rl, v_rr):
        """
        Convert wheel velocities to robot velocity

        Args:
            v_fl, v_fr, v_rl, v_rr: Wheel velocities in rad/s

        Returns:
            tuple: (vx, vy, wz) robot velocities (m/s, m/s, rad/s)
        """
        # Mecanum forward kinematics:
        # vx = r * (v_fl + v_fr + v_rl + v_rr) / 4
        # vy = r * (-v_fl + v_fr + v_rl - v_rr) / 4
        # wz = r * (-v_fl + v_fr - v_rl + v_rr) / (4 * (lx + ly))

        vx = self.wheel_radius * (v_fl + v_fr + v_rl + v_rr) / 4.0
        vy = self.wheel_radius * (-v_fl + v_fr + v_rl - v_rr) / 4.0
        wz = self.wheel_radius * (-v_fl + v_fr - v_rl + v_rr) / (4.0 * self.lx_plus_ly)

        return (vx, vy, wz)

    def apply_motor_directions(self, velocities, directions):
        """
        Apply motor direction multipliers

        Args:
            velocities: tuple of 4 wheel velocities
            directions: list of 4 direction multipliers (typically [-1, 1, -1, 1])

        Returns:
            tuple: adjusted velocities
        """
        return tuple(v * d for v, d in zip(velocities, directions))

    def limit_velocities(self, velocities, max_velocity):
        """
        Limit wheel velocities while preserving ratios

        Args:
            velocities: tuple of 4 wheel velocities
            max_velocity: maximum allowed velocity (rad/s)

        Returns:
            tuple: limited velocities
        """
        max_abs = max(abs(v) for v in velocities)

        if max_abs > max_velocity:
            scale = max_velocity / max_abs
            return tuple(v * scale for v in velocities)

        return velocities
