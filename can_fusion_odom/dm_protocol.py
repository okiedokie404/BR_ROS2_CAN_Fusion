#!/usr/bin/env python3
"""
DM motor drive protocol implementation for Python
Based on DM3519/DM3520 protocol
"""

import struct
import can


class DMProtocol:
    """
    DM motor drive CAN protocol

    Protocol constants from damiao.hpp
    """

    # CAN IDs
    SPEED_BASE = 0x200
    REGISTER_BROADCAST_ID = 0x7FF

    # Operations
    OP_READ = 0x33
    OP_WRITE = 0x55
    OP_STORE = 0xAA
    OP_ENABLE = 0xFC
    OP_DISABLE = 0xFD
    OP_CLEAR_ERROR = 0xFB

    @staticmethod
    def make_speed_frame(esc_id, velocity_rad_s):
        """
        Create speed command frame

        Args:
            esc_id: ESC ID (1-4)
            velocity_rad_s: Target velocity in rad/s

        Returns:
            can.Message
        """
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = struct.pack('<f', velocity_rad_s) + b'\x00\x00\x00\x00'

        return can.Message(
            arbitration_id=can_id,
            data=data[:4],  # Only 4 bytes for speed command
            is_extended_id=False
        )

    @staticmethod
    def make_enable_frame(esc_id):
        """
        Create motor enable frame

        Args:
            esc_id: ESC ID (1-4)

        Returns:
            can.Message
        """
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_ENABLE])

        return can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=False
        )

    @staticmethod
    def make_disable_frame(esc_id):
        """
        Create motor disable frame

        Args:
            esc_id: ESC ID (1-4)

        Returns:
            can.Message
        """
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_DISABLE])

        return can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=False
        )

    @staticmethod
    def make_clear_error_frame(esc_id):
        """
        Create clear error frame

        Args:
            esc_id: ESC ID (1-4)

        Returns:
            can.Message
        """
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_CLEAR_ERROR])

        return can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=False
        )

    @staticmethod
    def decode_feedback(msg, expected_mst_id):
        """
        Decode motor feedback frame

        Args:
            msg: can.Message
            expected_mst_id: Expected MST_ID

        Returns:
            dict with motor_id, error, position, velocity, torque, temps
            or None if not a feedback frame
        """
        if msg.arbitration_id != expected_mst_id or len(msg.data) != 8:
            return None

        # Check if it's a register reply (not feedback)
        if msg.data[2] == DMProtocol.OP_READ:
            return None

        motor_id = msg.data[0] & 0x0F
        error = msg.data[1]

        # Decode position, velocity, torque (implementation depends on encoding)
        # This is a simplified version - full implementation would decode fixed-point values

        return {
            'motor_id': motor_id,
            'error': error,
            'position_rad': 0.0,  # Would decode from data[2:4]
            'velocity_rad_s': 0.0,  # Would decode from data[4:6]
            'torque_nm': 0.0,  # Would decode from data[6:7]
            'temp_c': msg.data[7]  # Approximate
        }


class DMMotorController:
    """
    High-level controller for DM motors
    """

    def __init__(self, can_interface, motor_ids):
        """
        Args:
            can_interface: CAN interface name (e.g., 'can1')
            motor_ids: List of motor ESC IDs (e.g., [1, 2, 3, 4])
        """
        self.bus = can.Bus(channel=can_interface, interface='socketcan')
        self.motor_ids = motor_ids
        self.enabled = False

    def enable_all(self):
        """Enable all motors"""
        for motor_id in self.motor_ids:
            # Clear any errors first
            msg = DMProtocol.make_clear_error_frame(motor_id)
            self.bus.send(msg)

            # Enable motor
            msg = DMProtocol.make_enable_frame(motor_id)
            self.bus.send(msg)

        self.enabled = True

    def disable_all(self):
        """Disable all motors"""
        for motor_id in self.motor_ids:
            msg = DMProtocol.make_disable_frame(motor_id)
            self.bus.send(msg)

        self.enabled = False

    def send_velocities(self, velocities):
        """
        Send velocity commands to all motors

        Args:
            velocities: List of velocities in rad/s (same order as motor_ids)
        """
        if not self.enabled:
            return

        for motor_id, velocity in zip(self.motor_ids, velocities):
            msg = DMProtocol.make_speed_frame(motor_id, velocity)
            try:
                self.bus.send(msg, timeout=0.001)
            except can.CanError as e:
                print(f"Error sending to motor {motor_id}: {e}")

    def stop_all(self):
        """Send zero velocity to all motors"""
        self.send_velocities([0.0] * len(self.motor_ids))

    def close(self):
        """Clean shutdown"""
        self.stop_all()
        self.disable_all()
        self.bus.shutdown()
