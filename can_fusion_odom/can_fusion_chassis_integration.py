#!/usr/bin/env python3
"""
CAN Fusion Odometry + Chassis Control Integration (FIXED)
Reads encoder/IMU from ESP32 (can0) and sends velocity commands to chassis_control

Fixes applied:
- Corrected velocity calculation with yaw rotation (body frame)
- Added low-pass filter for velocity
- Added dynamic parameter callback
- Reset PID on timeout
- Clear CAN buffer completely
- Use time.monotonic() instead of time.time()
- Fixed node name to match YAML
"""

import struct
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Float32
import math
import socket
import json

try:
    import can
except ImportError:
    print("ERROR: python-can not installed. Install with: pip install python-can")
    exit(1)

from can_fusion_odom.pid_controller import DualPIDController


class CanFusionChassisIntegration(Node):
    def __init__(self):
        super().__init__("can_fusion_odom_node")  # Match YAML key

        # ===== CAN Parameters =====
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("publish_rate", 100.0)

        # ===== PID Parameters =====
        self.declare_parameter("pid.linear.kp", 1.0)
        self.declare_parameter("pid.linear.ki", 0.1)
        self.declare_parameter("pid.linear.kd", 0.05)
        self.declare_parameter("pid.angular.kp", 1.5)
        self.declare_parameter("pid.angular.ki", 0.1)
        self.declare_parameter("pid.angular.kd", 0.1)
        self.declare_parameter("pid.max_linear_velocity", 1.0)
        self.declare_parameter("pid.max_angular_velocity", 2.0)
        self.declare_parameter("pid.enable_control", False)

        # Velocity filter parameter
        self.declare_parameter("pid.velocity_filter_alpha", 0.3)  # EMA filter coefficient (0-1)

        # ===== Chassis Control Integration =====
        self.declare_parameter("chassis.integration_mode", "ros_topic")
        self.declare_parameter("chassis.cmd_topic", "/chassis/cmd_vel")
        self.declare_parameter("chassis.udp_host", "127.0.0.1")
        self.declare_parameter("chassis.udp_port", 9001)

        # Get parameters
        self.can_interface = self.get_parameter("can_interface").value
        self.can_bitrate = self.get_parameter("can_bitrate").value
        self.frame_id = self.get_parameter("frame_id").value

        # PID gains
        linear_kp = self.get_parameter("pid.linear.kp").value
        linear_ki = self.get_parameter("pid.linear.ki").value
        linear_kd = self.get_parameter("pid.linear.kd").value
        angular_kp = self.get_parameter("pid.angular.kp").value
        angular_ki = self.get_parameter("pid.angular.ki").value
        angular_kd = self.get_parameter("pid.angular.kd").value
        max_linear_vel = self.get_parameter("pid.max_linear_velocity").value
        max_angular_vel = self.get_parameter("pid.max_angular_velocity").value
        self.control_enabled = self.get_parameter("pid.enable_control").value
        self.velocity_filter_alpha = self.get_parameter("pid.velocity_filter_alpha").value

        # Chassis integration
        self.integration_mode = self.get_parameter("chassis.integration_mode").value
        self.chassis_cmd_topic = self.get_parameter("chassis.cmd_topic").value
        self.udp_host = self.get_parameter("chassis.udp_host").value
        self.udp_port = self.get_parameter("chassis.udp_port").value

        # Initialize PID controller
        self.pid = DualPIDController(
            linear_kp=linear_kp, linear_ki=linear_ki, linear_kd=linear_kd,
            angular_kp=angular_kp, angular_ki=angular_ki, angular_kd=angular_kd,
            max_linear_velocity=max_linear_vel,
            max_angular_velocity=max_angular_vel
        )

        # Initialize CAN bus
        try:
            self.bus = can.Bus(
                channel=self.can_interface,
                interface='socketcan',
                bitrate=self.can_bitrate
            )
            self.get_logger().info(f"CAN bus opened: {self.can_interface} @ {self.can_bitrate} bit/s")
        except Exception as e:
            self.get_logger().error(f"Failed to open CAN bus: {e}")
            raise

        # Initialize chassis control communication
        if self.integration_mode == "udp":
            self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.get_logger().info(f"UDP socket created: {self.udp_host}:{self.udp_port}")
        else:
            self.chassis_cmd_pub = self.create_publisher(Twist, self.chassis_cmd_topic, 10)
            self.get_logger().info(f"Publishing to: {self.chassis_cmd_topic}")

        # Data storage
        self.x = 0.0
        self.y = 0.0
        self.x_length = 0.0
        self.y_length = 0.0
        self.yaw = 0.0
        self.circle = 0

        # Velocity calculation (use monotonic time)
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_yaw = 0.0
        self.prev_time = None

        # Raw velocity before filtering
        self.raw_linear_vel = 0.0
        self.raw_angular_vel = 0.0

        # Filtered velocity (for PID)
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0

        # Command velocity
        self.cmd_linear_vel = 0.0
        self.cmd_angular_vel = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Publishers
        self.pose_pub = self.create_publisher(Pose2D, "pose", 10)
        self.distance_pub = self.create_publisher(Float32MultiArray, "distance", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom_raw", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)
        self.linear_error_pub = self.create_publisher(Float32, "pid/linear_error", 10)
        self.angular_error_pub = self.create_publisher(Float32, "pid/angular_error", 10)

        # Subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist, "cmd_vel", self.cmd_vel_callback, 10
        )

        # Register parameter callback for dynamic updates
        self.add_on_set_parameters_callback(self.parameters_callback)

        # Timers
        self.create_timer(0.001, self.read_can_callback)  # 1kHz
        self.create_timer(0.02, self.control_loop_callback)  # 50Hz

        self.get_logger().info(f"CAN Fusion + Chassis Integration started")
        self.get_logger().info(f"Sensors: {self.can_interface} | Motors: chassis_control ({self.integration_mode})")
        self.get_logger().info(f"PID Control: {'ENABLED' if self.control_enabled else 'DISABLED'}")

    def parameters_callback(self, params):
        """Handle dynamic parameter updates"""
        for param in params:
            name = param.name
            value = param.value

            # PID gains
            if name == "pid.linear.kp":
                self.pid.set_linear_gains(kp=value)
                self.get_logger().info(f"Updated linear Kp: {value}")
            elif name == "pid.linear.ki":
                self.pid.set_linear_gains(ki=value)
                self.get_logger().info(f"Updated linear Ki: {value}")
            elif name == "pid.linear.kd":
                self.pid.set_linear_gains(kd=value)
                self.get_logger().info(f"Updated linear Kd: {value}")
            elif name == "pid.angular.kp":
                self.pid.set_angular_gains(kp=value)
                self.get_logger().info(f"Updated angular Kp: {value}")
            elif name == "pid.angular.ki":
                self.pid.set_angular_gains(ki=value)
                self.get_logger().info(f"Updated angular Ki: {value}")
            elif name == "pid.angular.kd":
                self.pid.set_angular_gains(kd=value)
                self.get_logger().info(f"Updated angular Kd: {value}")
            elif name == "pid.max_linear_velocity":
                self.pid.linear_pid.set_output_limits(-value, value)
                self.get_logger().info(f"Updated max linear velocity: {value}")
            elif name == "pid.max_angular_velocity":
                self.pid.angular_pid.set_output_limits(-value, value)
                self.get_logger().info(f"Updated max angular velocity: {value}")
            elif name == "pid.enable_control":
                old_enabled = self.control_enabled
                self.control_enabled = value
                if old_enabled and not value:
                    # Disabling control - send stop and reset PID
                    self.send_chassis_command(0.0, 0.0)
                    self.pid.reset()
                    self.get_logger().info("Control DISABLED - PID reset and stop sent")
                elif not old_enabled and value:
                    self.get_logger().info("Control ENABLED")
            elif name == "pid.velocity_filter_alpha":
                self.velocity_filter_alpha = value
                self.get_logger().info(f"Updated velocity filter alpha: {value}")

        return rclpy.parameter.SetParametersResult(successful=True)

    def cmd_vel_callback(self, msg):
        """Receive velocity commands"""
        self.cmd_linear_vel = msg.linear.x
        self.cmd_angular_vel = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def read_can_callback(self):
        """Read CAN messages - clear buffer completely"""
        # Read up to 20 frames per callback to avoid buffer buildup
        for _ in range(20):
            msg = self.bus.recv(timeout=0.0)
            if msg is None:
                break
            self.process_can_message(msg)

    def process_can_message(self, msg):
        """Process CAN messages from ESP32"""
        can_id = msg.arbitration_id
        data = msg.data

        if can_id == 0x310 and len(data) == 8:
            self.x, self.y = struct.unpack("<ff", data)
            self.calculate_velocity()
            self.publish_pose()
            self.publish_odometry()

        elif can_id == 0x311 and len(data) == 8:
            self.x_length, self.y_length = struct.unpack("<ff", data)
            self.publish_distance()

        elif can_id == 0x313 and len(data) == 8:
            yaw_raw, circle_raw = struct.unpack("<ff", data)
            self.yaw = yaw_raw
            self.circle = int(circle_raw)
            self.publish_imu()

    def calculate_velocity(self):
        """Calculate velocity in body frame with low-pass filter"""
        current_time = time.monotonic()  # Use monotonic time

        if self.prev_time is None:
            self.prev_time = current_time
            self.prev_x = self.x
            self.prev_y = self.y
            self.prev_yaw = self.yaw
            return

        dt = current_time - self.prev_time
        if dt <= 0:
            return

        # Global frame velocity (mm/s → m/s)
        dx = (self.x - self.prev_x) / 1000.0
        dy = (self.y - self.prev_y) / 1000.0
        vx_global = dx / dt
        vy_global = dy / dt

        # Rotate to body frame using current yaw
        yaw_rad = math.radians(self.yaw)
        cos_yaw = math.cos(yaw_rad)
        sin_yaw = math.sin(yaw_rad)

        vx_body =  vx_global * cos_yaw + vy_global * sin_yaw
        vy_body = -vx_global * sin_yaw + vy_global * cos_yaw

        # Linear velocity (forward/backward with sign)
        self.raw_linear_vel = vx_body

        # Angular velocity
        dyaw = self.yaw - self.prev_yaw
        if dyaw > 180:
            dyaw -= 360
        elif dyaw < -180:
            dyaw += 360
        self.raw_angular_vel = math.radians(dyaw) / dt

        # Apply EMA low-pass filter
        alpha = self.velocity_filter_alpha
        self.current_linear_vel = alpha * self.raw_linear_vel + (1 - alpha) * self.current_linear_vel
        self.current_angular_vel = alpha * self.raw_angular_vel + (1 - alpha) * self.current_angular_vel

        self.prev_x = self.x
        self.prev_y = self.y
        self.prev_yaw = self.yaw
        self.prev_time = current_time

    def control_loop_callback(self):
        """PID control loop"""
        if not self.control_enabled:
            return

        # Command timeout with PID reset
        time_since_cmd = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if time_since_cmd > 1.0:
            self.cmd_linear_vel = 0.0
            self.cmd_angular_vel = 0.0
            self.pid.reset()  # Reset PID integral on timeout

        # Run PID (use monotonic time)
        current_time = time.monotonic()
        linear_output, angular_output = self.pid.update(
            self.cmd_linear_vel, self.current_linear_vel,
            self.cmd_angular_vel, self.current_angular_vel,
            current_time
        )

        # Send to chassis_control
        self.send_chassis_command(linear_output, angular_output)

        # Debug info
        linear_error = self.cmd_linear_vel - self.current_linear_vel
        angular_error = self.cmd_angular_vel - self.current_angular_vel
        self.linear_error_pub.publish(Float32(data=linear_error))
        self.angular_error_pub.publish(Float32(data=angular_error))

    def send_chassis_command(self, linear_vel, angular_vel):
        """Send velocity command to chassis_control"""
        if self.integration_mode == "ros_topic":
            msg = Twist()
            msg.linear.x = linear_vel
            msg.angular.z = angular_vel
            self.chassis_cmd_pub.publish(msg)

        elif self.integration_mode == "udp":
            cmd = {
                "vx": linear_vel,
                "vy": 0.0,
                "wz": angular_vel
            }
            try:
                self.udp_socket.sendto(
                    json.dumps(cmd).encode(),
                    (self.udp_host, self.udp_port)
                )
            except Exception as e:
                self.get_logger().error(f"UDP send failed: {e}")

    def publish_pose(self):
        """Publish 2D pose"""
        msg = Pose2D()
        msg.x = self.x / 1000.0
        msg.y = self.y / 1000.0
        msg.theta = math.radians(self.yaw)
        self.pose_pub.publish(msg)

    def publish_distance(self):
        """Publish distance traveled"""
        msg = Float32MultiArray()
        msg.data = [self.x_length / 1000.0, self.y_length / 1000.0]
        self.distance_pub.publish(msg)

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
        msg.twist.twist.linear.x = self.current_linear_vel
        msg.twist.twist.angular.z = self.current_angular_vel

        self.odom_pub.publish(msg)

    def publish_imu(self):
        """Publish IMU"""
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
        if self.control_enabled:
            self.send_chassis_command(0.0, 0.0)

        if hasattr(self, 'bus') and self.bus:
            self.bus.shutdown()

        if self.integration_mode == "udp" and hasattr(self, 'udp_socket'):
            self.udp_socket.close()

        self.get_logger().info("Shutdown complete")


def main(args=None):
    rclpy.init(args=args)
    node = CanFusionChassisIntegration()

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
