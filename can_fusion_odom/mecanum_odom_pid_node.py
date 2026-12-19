#!/usr/bin/env python3
"""
Integrated CAN Fusion Odometry + Mecanum PID Control
- Reads encoder/IMU from can0 (ESP32)
- Controls 4-wheel mecanum chassis on can1 (DM drives)
- PID velocity control with adjustable ROS2 parameters
"""

import struct
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Float32
import math

try:
    import can
except ImportError:
    print("ERROR: python-can not installed. Install with: pip install python-can")
    exit(1)

from can_fusion_odom.pid_controller import PIDController
from can_fusion_odom.mecanum_kinematics import MecanumKinematics
from can_fusion_odom.dm_protocol import DMMotorController


class MecanumOdomPIDNode(Node):
    def __init__(self):
        super().__init__("mecanum_odom_pid_node")

        # ===== CAN Interfaces =====
        self.declare_parameter("can0_interface", "can0")  # ESP32 sensors
        self.declare_parameter("can1_interface", "can1")  # DM motors
        self.declare_parameter("can0_bitrate", 500000)
        self.declare_parameter("frame_id", "base_link")

        # ===== Mecanum Chassis Parameters =====
        self.declare_parameter("mecanum.wheel_radius", 0.075)  # meters
        self.declare_parameter("mecanum.wheelbase", 0.40)  # meters
        self.declare_parameter("mecanum.track", 0.35)  # meters
        self.declare_parameter("mecanum.motor_ids", [1, 2, 3, 4])
        self.declare_parameter("mecanum.motor_directions", [-1, 1, -1, 1])
        self.declare_parameter("mecanum.max_motor_speed", 30.0)  # rad/s

        # ===== PID Parameters =====
        self.declare_parameter("pid.vx.kp", 1.0)
        self.declare_parameter("pid.vx.ki", 0.1)
        self.declare_parameter("pid.vx.kd", 0.05)

        self.declare_parameter("pid.vy.kp", 1.0)
        self.declare_parameter("pid.vy.ki", 0.1)
        self.declare_parameter("pid.vy.kd", 0.05)

        self.declare_parameter("pid.wz.kp", 1.5)
        self.declare_parameter("pid.wz.ki", 0.1)
        self.declare_parameter("pid.wz.kd", 0.1)

        self.declare_parameter("pid.max_linear_velocity", 1.0)  # m/s
        self.declare_parameter("pid.max_angular_velocity", 2.0)  # rad/s
        self.declare_parameter("pid.enable_control", False)  # Safety

        # Get parameters
        self.can0_interface = self.get_parameter("can0_interface").value
        self.can1_interface = self.get_parameter("can1_interface").value
        self.can0_bitrate = self.get_parameter("can0_bitrate").value
        self.frame_id = self.get_parameter("frame_id").value

        # Mecanum parameters
        wheel_radius = self.get_parameter("mecanum.wheel_radius").value
        wheelbase = self.get_parameter("mecanum.wheelbase").value
        track = self.get_parameter("mecanum.track").value
        self.motor_ids = self.get_parameter("mecanum.motor_ids").value
        self.motor_directions = self.get_parameter("mecanum.motor_directions").value
        self.max_motor_speed = self.get_parameter("mecanum.max_motor_speed").value

        # PID parameters
        vx_kp = self.get_parameter("pid.vx.kp").value
        vx_ki = self.get_parameter("pid.vx.ki").value
        vx_kd = self.get_parameter("pid.vx.kd").value

        vy_kp = self.get_parameter("pid.vy.kp").value
        vy_ki = self.get_parameter("pid.vy.ki").value
        vy_kd = self.get_parameter("pid.vy.kd").value

        wz_kp = self.get_parameter("pid.wz.kp").value
        wz_ki = self.get_parameter("pid.wz.ki").value
        wz_kd = self.get_parameter("pid.wz.kd").value

        max_linear_vel = self.get_parameter("pid.max_linear_velocity").value
        max_angular_vel = self.get_parameter("pid.max_angular_velocity").value
        self.control_enabled = self.get_parameter("pid.enable_control").value

        # Initialize kinematics
        self.kinematics = MecanumKinematics(wheel_radius, wheelbase, track)

        # Initialize PID controllers (one for each DOF)
        self.pid_vx = PIDController(
            kp=vx_kp, ki=vx_ki, kd=vx_kd,
            output_min=-max_linear_vel, output_max=max_linear_vel
        )
        self.pid_vy = PIDController(
            kp=vy_kp, ki=vy_ki, kd=vy_kd,
            output_min=-max_linear_vel, output_max=max_linear_vel
        )
        self.pid_wz = PIDController(
            kp=wz_kp, ki=wz_ki, kd=wz_kd,
            output_min=-max_angular_vel, output_max=max_angular_vel
        )

        # Initialize CAN0 bus (sensors from ESP32)
        try:
            self.can0_bus = can.Bus(
                channel=self.can0_interface,
                interface='socketcan',
                bitrate=self.can0_bitrate
            )
            self.get_logger().info(f"CAN0 opened: {self.can0_interface} @ {self.can0_bitrate} bit/s (sensors)")
        except Exception as e:
            self.get_logger().error(f"Failed to open CAN0: {e}")
            raise

        # Initialize CAN1 motor controller
        try:
            self.motor_controller = DMMotorController(self.can1_interface, self.motor_ids)
            self.get_logger().info(f"CAN1 opened: {self.can1_interface} (DM motors)")
        except Exception as e:
            self.get_logger().error(f"Failed to open CAN1: {e}")
            raise

        # Data storage - position (from CAN0/ESP32)
        self.x = 0.0  # mm
        self.y = 0.0  # mm
        self.yaw = 0.0  # degrees
        self.circle = 0

        # Velocity calculation
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_yaw = 0.0
        self.prev_time = None
        self.current_vx = 0.0  # m/s
        self.current_vy = 0.0  # m/s
        self.current_wz = 0.0  # rad/s

        # Command velocity (setpoint)
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Publishers
        self.pose_pub = self.create_publisher(Pose2D, "pose", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom_raw", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)

        # PID debug publishers
        self.vx_error_pub = self.create_publisher(Float32, "pid/vx_error", 10)
        self.vy_error_pub = self.create_publisher(Float32, "pid/vy_error", 10)
        self.wz_error_pub = self.create_publisher(Float32, "pid/wz_error", 10)
        self.wheel_speeds_pub = self.create_publisher(Float32MultiArray, "pid/wheel_speeds", 10)

        # Subscribers
        # Use absolute topic name so the node works correctly under any namespace.
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_vel_callback,
            10
        )

        # Timers
        self.create_timer(0.001, self.read_can0_callback)  # Read sensors at 1kHz
        self.create_timer(0.02, self.control_loop_callback)  # Control at 50Hz

        self.get_logger().info(f"Mecanum Odometry + PID Control node started")
        self.get_logger().info(f"PID Control: {'ENABLED' if self.control_enabled else 'DISABLED'}")
        self.get_logger().info(f"Vx PID: Kp={vx_kp}, Ki={vx_ki}, Kd={vx_kd}")
        self.get_logger().info(f"Vy PID: Kp={vy_kp}, Ki={vy_ki}, Kd={vy_kd}")
        self.get_logger().info(f"Wz PID: Kp={wz_kp}, Ki={wz_ki}, Kd={wz_kd}")

        # Enable motors if control is enabled
        if self.control_enabled:
            self.motor_controller.enable_all()
            self.get_logger().info("Motors ENABLED")

    def cmd_vel_callback(self, msg):
        """Receive velocity commands"""
        self.cmd_vx = msg.linear.x
        self.cmd_vy = msg.linear.y
        self.cmd_wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def read_can0_callback(self):
        """Read CAN0 messages from ESP32 (non-blocking)"""
        msg = self.can0_bus.recv(timeout=0.0)
        if msg is not None:
            self.process_can0_message(msg)

    def process_can0_message(self, msg):
        """Process CAN0 message from ESP32"""
        can_id = msg.arbitration_id
        data = msg.data

        if can_id == 0x310 and len(data) == 8:
            # Position: x (float32), y (float32)
            self.x, self.y = struct.unpack("<ff", data)
            self.calculate_velocity()
            self.publish_pose()
            self.publish_odometry()

        elif can_id == 0x313 and len(data) == 8:
            # IMU: yaw (float32), circle (float32)
            yaw_raw, circle_raw = struct.unpack("<ff", data)
            self.yaw = yaw_raw
            self.circle = int(circle_raw)
            self.publish_imu()

    def calculate_velocity(self):
        """Calculate current velocity from position changes"""
        current_time = time.time()

        if self.prev_time is None:
            self.prev_time = current_time
            self.prev_x = self.x
            self.prev_y = self.y
            self.prev_yaw = self.yaw
            return

        dt = current_time - self.prev_time
        if dt <= 0:
            return

        # Calculate velocity in body frame
        dx = (self.x - self.prev_x) / 1000.0  # mm to m
        dy = (self.y - self.prev_y) / 1000.0

        # Convert to body frame using yaw
        yaw_rad = math.radians(self.yaw)
        self.current_vx = (dx * math.cos(yaw_rad) + dy * math.sin(yaw_rad)) / dt
        self.current_vy = (-dx * math.sin(yaw_rad) + dy * math.cos(yaw_rad)) / dt

        # Angular velocity
        dyaw = self.yaw - self.prev_yaw
        if dyaw > 180:
            dyaw -= 360
        elif dyaw < -180:
            dyaw += 360
        self.current_wz = math.radians(dyaw) / dt

        # Update previous values
        self.prev_x = self.x
        self.prev_y = self.y
        self.prev_yaw = self.yaw
        self.prev_time = current_time

    def control_loop_callback(self):
        """PID control loop - runs at 50Hz"""
        if not self.control_enabled:
            return

        # Drain CAN1 feedback frames and run health checks each cycle.
        self.motor_controller.drain_feedback()
        self.motor_controller.check_health()

        if self.motor_controller.fault_latched:
            self.get_logger().error(
                f"Motor fault: {self.motor_controller.fault_reason}",
                throttle_duration_sec=5.0
            )
            return

        # Check for command timeout (1 second)
        time_since_cmd = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if time_since_cmd > 1.0:
            self.cmd_vx = 0.0
            self.cmd_vy = 0.0
            self.cmd_wz = 0.0

        # PID output is a velocity correction; add feedforward (cmd_vel) on top
        # so the drive tracks the setpoint without depending entirely on Ki.
        # Re-tune gains after enabling feedforward: smaller Kp/Ki are typical.
        current_time = time.time()
        vx_correction = self.pid_vx.update(self.cmd_vx, self.current_vx, current_time)
        vy_correction = self.pid_vy.update(self.cmd_vy, self.current_vy, current_time)
        wz_correction = self.pid_wz.update(self.cmd_wz, self.current_wz, current_time)

        target_vx = self.cmd_vx + vx_correction
        target_vy = self.cmd_vy + vy_correction
        target_wz = self.cmd_wz + wz_correction

        # Convert to wheel velocities using mecanum kinematics
        wheel_vels = self.kinematics.inverse_kinematics(target_vx, target_vy, target_wz)

        # Apply motor directions
        wheel_vels = self.kinematics.apply_motor_directions(wheel_vels, self.motor_directions)

        # Limit velocities
        wheel_vels = self.kinematics.limit_velocities(wheel_vels, self.max_motor_speed)

        # Send to motors
        self.motor_controller.send_velocities(wheel_vels)

        # Publish debug info
        self.vx_error_pub.publish(Float32(data=self.cmd_vx - self.current_vx))
        self.vy_error_pub.publish(Float32(data=self.cmd_vy - self.current_vy))
        self.wz_error_pub.publish(Float32(data=self.cmd_wz - self.current_wz))

        wheel_msg = Float32MultiArray()
        wheel_msg.data = list(wheel_vels)
        self.wheel_speeds_pub.publish(wheel_msg)

    def publish_pose(self):
        """Publish 2D pose"""
        msg = Pose2D()
        msg.x = self.x / 1000.0
        msg.y = self.y / 1000.0
        msg.theta = math.radians(self.yaw)
        self.pose_pub.publish(msg)

    def publish_odometry(self):
        """Publish odometry with velocity"""
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = self.frame_id

        # Position
        msg.pose.pose.position.x = self.x / 1000.0
        msg.pose.pose.position.y = self.y / 1000.0
        msg.pose.pose.position.z = 0.0

        # Orientation
        yaw_rad = math.radians(self.yaw)
        msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        # Velocity
        msg.twist.twist.linear.x = self.current_vx
        msg.twist.twist.linear.y = self.current_vy
        msg.twist.twist.angular.z = self.current_wz

        self.odom_pub.publish(msg)

    def publish_imu(self):
        """Publish IMU orientation"""
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"

        yaw_continuous = self.circle * 360.0 + self.yaw
        yaw_rad = math.radians(yaw_continuous)

        msg.orientation.z = math.sin(yaw_rad / 2.0)
        msg.orientation.w = math.cos(yaw_rad / 2.0)
        msg.orientation_covariance[0] = -1.0

        self.imu_pub.publish(msg)

    def shutdown(self):
        """Clean shutdown"""
        self.get_logger().info("Shutting down...")

        # Stop motors (3x zero frames) and disable drives, then close CAN1.
        if hasattr(self, 'motor_controller'):
            self.motor_controller.close()

        # Close CAN buses
        if hasattr(self, 'can0_bus') and self.can0_bus:
            self.can0_bus.shutdown()

        self.get_logger().info("Shutdown complete")


def main(args=None):
    rclpy.init(args=args)
    node = MecanumOdomPIDNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
