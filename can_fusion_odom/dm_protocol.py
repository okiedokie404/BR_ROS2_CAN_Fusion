#!/usr/bin/env python3
"""
DM motor drive protocol implementation for Python
Based on DM3519/DM3520 protocol; ported from chassis_control/src/damiao.cpp
"""

import struct
import time
import can


class DMProtocol:
    """
    DM motor drive CAN protocol constants and frame builders.
    """

    # CAN IDs
    SPEED_BASE = 0x200
    REGISTER_BROADCAST_ID = 0x7FF

    # Operation bytes (data[7] in control frames, data[2] in register frames)
    OP_READ = 0x33
    OP_WRITE = 0x55
    OP_STORE = 0xAA
    OP_ENABLE = 0xFC
    OP_DISABLE = 0xFD
    OP_CLEAR_ERROR = 0xFB

    @staticmethod
    def from_fixed(raw, max_raw, range_val):
        """Convert a fixed-point integer to physical units (matches C++ fromFixed).
        Maps [0, max_raw] → [-range_val, +range_val]."""
        return (raw / max_raw) * 2.0 * range_val - range_val

    @staticmethod
    def make_speed_frame(esc_id, velocity_rad_s):
        """4-byte speed command frame (little-endian float32)."""
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = struct.pack('<f', float(velocity_rad_s))
        return can.Message(arbitration_id=can_id, data=data, is_extended_id=False)

    @staticmethod
    def make_enable_frame(esc_id):
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_ENABLE])
        return can.Message(arbitration_id=can_id, data=data, is_extended_id=False)

    @staticmethod
    def make_disable_frame(esc_id):
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_DISABLE])
        return can.Message(arbitration_id=can_id, data=data, is_extended_id=False)

    @staticmethod
    def make_clear_error_frame(esc_id):
        """Clear a latched protection fault (e.g. 0xD comm-lost) on the drive."""
        can_id = DMProtocol.SPEED_BASE + esc_id
        data = b'\xFF\xFF\xFF\xFF\xFF\xFF\xFF' + bytes([DMProtocol.OP_CLEAR_ERROR])
        return can.Message(arbitration_id=can_id, data=data, is_extended_id=False)

    @staticmethod
    def decode_feedback(msg, expected_mst_id, pmax=12.5, vmax=45.0, tmax=8.0):
        """
        Decode a motor feedback frame (matches C++ decodeFeedback in damiao.cpp).

        Frame layout (8 bytes):
          data[0]:   (error_code << 4) | motor_id
          data[1-2]: position, 16-bit fixed-point, range ±pmax rad
          data[3-4]: velocity, 12-bit upper half, range ±vmax rad/s
          data[4-5]: torque, 12-bit lower half, range ±tmax Nm
          data[6]:   MOS temperature °C
          data[7]:   rotor temperature °C

        Returns a dict or None if this frame is not a valid feedback for
        expected_mst_id (register replies share the same CAN ID and are
        filtered out by the data[2]==OP_READ check).
        """
        if msg.arbitration_id != expected_mst_id or len(msg.data) != 8:
            return None
        # Register reply: data[2] == 0x33 (OP_READ) — skip, not feedback
        if msg.data[2] == DMProtocol.OP_READ:
            return None

        d = msg.data
        motor_id = d[0] & 0x0F
        error = (d[0] >> 4) & 0x0F  # corrected from d[1]; matches C++ fb.error

        position_raw = (d[1] << 8) | d[2]              # 16-bit
        velocity_raw = (d[3] << 4) | (d[4] >> 4)        # 12-bit upper
        torque_raw = ((d[4] & 0x0F) << 8) | d[5]        # 12-bit lower

        return {
            'motor_id': motor_id,
            'error': error,
            'position_rad': DMProtocol.from_fixed(position_raw, 65535, pmax),
            'velocity_rad_s': DMProtocol.from_fixed(velocity_raw, 4095, vmax),
            'torque_nm': DMProtocol.from_fixed(torque_raw, 4095, tmax),
            'mos_temp_c': float(d[6]),
            'rotor_temp_c': float(d[7]),
        }


# linux/can/error.h: CAN_ERR_BUSOFF = 0x00000040
_CAN_ERR_BUSOFF = 0x00000040


class DMMotorController:
    """
    High-level controller for the four DM drives on one SocketCAN interface.

    Ports the runtime protections of chassis_control (C++ ChassisController):
    - clear-error → delay → enable startup sequence
    - per-motor feedback tracking with timeout fault latch
    - comm-lost (0xD) automatic recovery, up to MAX_REENABLE_ATTEMPTS
    - consecutive send-failure latch (>10) and CAN BUS-OFF shutdown
    - shutdown sends three zero-velocity frames before disabling
    """

    MAX_REENABLE_ATTEMPTS = 3
    _ERR_DISABLED = 0x00
    _ERR_ENABLED = 0x01
    _ERR_COMM_LOST = 0x0D

    def __init__(self, can_interface, motor_ids, mst_ids=None,
                 feedback_timeout_s=0.5, pmax=12.5, vmax=45.0, tmax=8.0):
        """
        Args:
            can_interface: SocketCAN channel, e.g. 'can1'.
            motor_ids: ESC IDs in wheel order, e.g. [1, 2, 3, 4].
            mst_ids: feedback CAN IDs; defaults to motor_ids (DM MST_ID == ESC_ID).
            feedback_timeout_s: latch a fault when a motor goes silent this long.
            pmax, vmax, tmax: fixed-point decode ranges; must match the
                PMAX/VMAX/TMAX registers on the drives.
        """
        self.bus = can.Bus(channel=can_interface, interface='socketcan')
        self.motor_ids = list(motor_ids)
        self.mst_ids = list(mst_ids) if mst_ids is not None else list(motor_ids)
        self.feedback_timeout_s = feedback_timeout_s
        self.pmax = pmax
        self.vmax = vmax
        self.tmax = tmax
        self.enabled = False

        # Per-motor runtime state
        self._feedback = {mid: None for mid in self.motor_ids}
        self._feedback_valid = {mid: False for mid in self.motor_ids}
        self._feedback_time = {mid: 0.0 for mid in self.motor_ids}
        self._reenable_attempts = {mid: 0 for mid in self.motor_ids}
        self._last_reenable_time = {mid: 0.0 for mid in self.motor_ids}

        # Health
        self.consecutive_send_failures = 0
        self.fault_latched = False
        self.fault_reason = ""

    def enable_all(self):
        """
        Enable all motors.
        Sends clear-error first (clears 0xD comm-lost and other latched faults),
        waits 50 ms, then sends enable; waits another 100 ms for drives to respond.
        Matches C++ ChassisController::enableAndCheckStartup() timing.
        """
        for motor_id in self.motor_ids:
            self.bus.send(DMProtocol.make_clear_error_frame(motor_id))
        time.sleep(0.05)  # give drives time to clear the fault before enable
        for motor_id in self.motor_ids:
            self.bus.send(DMProtocol.make_enable_frame(motor_id))
        time.sleep(0.10)  # allow drives to transition; check feedback after this
        self.enabled = True

    def disable_all(self):
        """Disable all motors."""
        for motor_id in self.motor_ids:
            self.bus.send(DMProtocol.make_disable_frame(motor_id))
        self.enabled = False

    def drain_feedback(self):
        """
        Drain all pending CAN1 frames non-blocking.
        Updates per-motor feedback state; detects BUS-OFF from CAN error frames.
        Call once at the top of each control cycle, before check_health().
        """
        while True:
            msg = self.bus.recv(timeout=0.0)
            if msg is None:
                break
            if msg.is_error_frame:
                if msg.arbitration_id & _CAN_ERR_BUSOFF:
                    self._latch_fault("CAN BUS-OFF")
                continue
            for esc_id, mst_id in zip(self.motor_ids, self.mst_ids):
                if msg.arbitration_id != mst_id:
                    continue
                fb = DMProtocol.decode_feedback(
                    msg, mst_id, self.pmax, self.vmax, self.tmax)
                if fb is not None and fb['motor_id'] == (esc_id & 0x0F):
                    self._feedback[esc_id] = fb
                    self._feedback_valid[esc_id] = True
                    self._feedback_time[esc_id] = time.monotonic()

    def check_health(self):
        """
        Inspect feedback timestamps and error codes; take corrective action.

        - Feedback gap > feedback_timeout_s  → latch fault
        - error == 0xD (comm-lost)           → clear + re-enable, up to 3 times
        - other non-zero/non-one error       → latch fault
        - consecutive_send_failures > 10     → latch fault

        Call after drain_feedback() each cycle.
        """
        if self.fault_latched:
            return
        now = time.monotonic()
        for esc_id in self.motor_ids:
            if not self._feedback_valid[esc_id]:
                continue  # pre-first-feedback; startup grace is caller's concern
            age = now - self._feedback_time[esc_id]
            if age > self.feedback_timeout_s:
                self._latch_fault(f"feedback timeout for motor {esc_id}")
                return
            error = self._feedback[esc_id]['error']
            if error == self._ERR_COMM_LOST:
                if self._reenable_attempts[esc_id] >= self.MAX_REENABLE_ATTEMPTS:
                    self._latch_fault(f"motor {esc_id} stayed in comm-lost")
                    return
                if now - self._last_reenable_time[esc_id] > 0.2:
                    self.bus.send(DMProtocol.make_clear_error_frame(esc_id))
                    self.bus.send(DMProtocol.make_enable_frame(esc_id))
                    self._last_reenable_time[esc_id] = now
                    self._reenable_attempts[esc_id] += 1
            elif error not in (self._ERR_DISABLED, self._ERR_ENABLED):
                self._latch_fault(f"motor {esc_id} error 0x{error:X}")
                return
            else:
                self._reenable_attempts[esc_id] = 0

        if self.consecutive_send_failures > 10:
            self._latch_fault("repeated CAN send failures (>10 consecutive)")

    def _latch_fault(self, reason):
        if not self.fault_latched:
            self.fault_latched = True
            self.fault_reason = reason
            print(f"[FAULT] {reason}")
            # Zero velocities immediately on fault
            try:
                for mid in self.motor_ids:
                    self.bus.send(
                        DMProtocol.make_speed_frame(mid, 0.0), timeout=0.001)
            except Exception:
                pass

    def send_velocities(self, velocities):
        """
        Send velocity commands (rad/s) to each motor in order.
        Blocks nothing if not enabled or a fault is latched; counts consecutive
        send failures and latches a fault after 10 straight failures.
        """
        if not self.enabled or self.fault_latched:
            return
        all_ok = True
        for motor_id, velocity in zip(self.motor_ids, velocities):
            try:
                self.bus.send(
                    DMProtocol.make_speed_frame(motor_id, velocity), timeout=0.001)
            except can.CanError as e:
                print(f"CAN error sending to motor {motor_id}: {e}")
                all_ok = False
        if all_ok:
            self.consecutive_send_failures = 0
        else:
            self.consecutive_send_failures += 1

    def stop_all(self):
        """Send zero velocity to all motors."""
        self.send_velocities([0.0] * len(self.motor_ids))

    def close(self):
        """
        Clean shutdown: send three zero-velocity frames (10 ms apart), then
        disable the drives, then shut the CAN socket down. Matches C++
        ChassisController::shutdown() frame count and spacing.
        """
        if self.enabled:
            for _ in range(3):
                for mid in self.motor_ids:
                    try:
                        self.bus.send(
                            DMProtocol.make_speed_frame(mid, 0.0), timeout=0.001)
                    except Exception:
                        pass
                time.sleep(0.01)
            self.disable_all()
        self.bus.shutdown()




