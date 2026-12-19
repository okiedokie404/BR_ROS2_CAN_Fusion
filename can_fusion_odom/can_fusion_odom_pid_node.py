#!/usr/bin/env python3
"""
CAN Fusion Odometry + PID Velocity Control Node
Reads encoder/IMU data from ESP32 and provides PID velocity control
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

from can_fusion_odom.pid_controller import DualPIDController


class CanFusionOdomWithPID(Node):
    def __init__(self):
        super().__init__("can_fusion_odom_node")

        # ===== CAN Parameters =====
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("publish_rate", 100.0)

        # ===== PID Parameters =====
        # Linear velocity PID
        self.declare_parameter("pid.linear.kp", 1.0)
        self.declare_parameter("pid.linear.ki", 0.1)
        self.declare_parameter("pid.linear.kd", 0.05)

        # Angular velocity PID
        self.declare_parameter("pid.angular.kp", 1.5)
        self.declare_parameter("pid.angular.ki", 0.1)
        self.declare_parameter("pid.angular.kd", 0.1)

        # Velocity limits
        self.declare_parameter("pid.max_linear_velocity", 1.0)  # m/s
        self.declare_parameter("pid.max_angular_velocity", 2.0)  # rad/s

        # Motor control limits
        self.declare_parameter("pid.max_motor_command", 255)  # PWM value (0-255)
        self.declare_parameter("pid.enable_control", False)  # Safety: disabled by default

        # Robot geometry
        self.declare_parameter("robot.wheelbase", 0.085)  # meters (from GUIDE.md: 85mm)
        self.declare_parameter("robot.wheel_diameter", 0.060)  # meters (from GUIDE.md: 60mm)

        # Get parameters
        self.can_interface = self.get_parameter("can_interface").value
        self.can_bitrate = self.get_parameter("can_bitrate").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate = self.get_parameter("publish_rate").value

        # PID gains
        linear_kp = self.get_parameter("pid.linear.kp").value
        linear_ki = self.get_parameter("pid.linear.ki").value
        linear_kd = self.get_parameter("pid.linear.kd").value
        angular_kp = self.get_parameter("pid.angular.kp").value
        angular_ki = self.get_parameter("pid.angular.ki").value
        angular_kd = self.get_parameter("pid.angular.kd").value

        max_linear_vel = self.get_parameter("pid.max_linear_velocity").value
        max_angular_vel = self.get_parameter("pid.max_angular_velocity").value
        self.max_motor_cmd = self.get_parameter("pid.max_motor_command").value
        self.control_enabled = self.get_parameter("pid.enable_control").value

        self.wheelbase = self.get_parameter("robot.wheelbase").value
        self.wheel_diameter = self.get_parameter("robot.wheel_diameter").value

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

        # Data storage - position (from CAN)
        self.x = 0.0              # mm
        self.y = 0.0              # mm
        self.x_length = 0.0       # mm
        self.y_length = 0.0       # mm
        self.yaw = 0.0            # degrees
        self.circle = 0           # full rotations

        # Velocity calculation
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_yaw = 0.0
        self.prev_time = None
        self.current_linear_vel = 0.0  # m/s
        self.current_angular_vel = 0.0  # rad/s

        # Command velocity (setpoint)
        self.cmd_linear_vel = 0.0
        self.cmd_angular_vel = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Publishers
        self.pose_pub = self.create_publisher(Pose2D, "pose", 10)
        self.distance_pub = self.create_publisher(Float32MultiArray, "distance", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom_raw", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)

        # PID debug publishers
        self.linear_error_pub = self.create_publisher(Float32, "pid/linear_error", 10)
        self.angular_error_pub = self.create_publisher(Float32, "pid/angular_error", 10)
        self.motor_left_pub = self.create_publisher(Float32, "pid/motor_left", 10)
        self.motor_right_pub = self.create_publisher(Float32, "pid/motor_right", 10)

        # Subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            "cmd_vel",
            self.cmd_vel_callback,
            10
        )

        # Timers
        self.create_timer(0.001, self.read_can_callback)  # Read CAN at 1kHz
        self.create_timer(0.02, self.control_loop_callback)  # Control at 50Hz

        self.get_logger().info(f"CAN Fusion Odometry + PID Control node started")
        self.get_logger().info(f"PID Control: {'ENABLED' if self.control_enabled else 'DISABLED'}")
        self.get_logger().info(f"Linear PID: Kp={linear_kp}, Ki={linear_ki}, Kd={linear_kd}")
        self.get_logger().info(f"Angular PID: Kp={angular_kp}, Ki={angular_ki}, Kd={angular_kd}")

    def cmd_vel_callback(self, msg):
        """Receive velocity commands"""
        self.cmd_linear_vel = msg.linear.x
        self.cmd_angular_vel = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def read_can_callback(self):
        """Read CAN messages (non-blocking)"""
        msg = self.bus.recv(timeout=0.0)
        if msg is not None:
            self.process_can_message(msg)

    def process_can_message(self, msg):
        """Process received CAN message"""
        can_id = msg.arbitration_id
        data = msg.data

        if can_id == 0x310 and len(data) == 8:
            # Position: x (float32), y (float32)
            self.x, self.y = struct.unpack("<ff", data)
            self.calculate_velocity()
            self.publish_pose()
            self.publish_odometry()

        elif can_id == 0x311 and len(data) == 8:
            # Distance: x_length (float32), y_length (float32)
            self.x_length, self.y_length = struct.unpack("<ff", data)
            self.publish_distance()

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

        # Calculate linear velocity (m/s)
        dx = (self.x - self.prev_x) / 1000.0  # Convert mm to m
        dy = (self.y - self.prev_y) / 1000.0
        distance = math.sqrt(dx*dx + dy*dy)
        self.current_linear_vel = distance / dt

        # Calculate angular velocity (rad/s)
        dyaw = self.yaw - self.prev_yaw
        # Handle wraparound at 360 degrees
        if dyaw > 180:
            dyaw -= 360
        elif dyaw < -180:
            dyaw += 360
        self.current_angular_vel = math.radians(dyaw) / dt

        # Update previous values
        self.prev_x = self.x
        self.prev_y = self.y
        self.prev_yaw = self.yaw
        self.prev_time = current_time

    def control_loop_callback(self):
        """PID control loop - runs at 50Hz"""
        if not self.control_enabled:
            return

        # Check for command timeout (stop if no command for 1 second)
        time_since_cmd = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if time_since_cmd > 1.0:
            self.cmd_linear_vel = 0.0
            self.cmd_angular_vel = 0.0

        # Run PID controllers
        current_time = time.time()
        linear_output, angular_output = self.pid.update(
            self.cmd_linear_vel, self.current_linear_vel,
            self.cmd_angular_vel, self.current_angular_vel,
            current_time
        )

        # Convert to differential drive motor commands
        left_motor, right_motor = self.velocity_to_motors(linear_output, angular_output)

        # Send motor commands via CAN
        self.send_motor_commands(left_motor, right_motor)

        # Publish debug info
        linear_error = self.cmd_linear_vel - self.current_linear_vel
        angular_error = self.cmd_angular_vel - self.current_angular_vel

        self.linear_error_pub.publish(Float32(data=linear_error))
        self.angular_error_pub.publish(Float32(data=angular_error))
        self.motor_left_pub.publish(Float32(data=left_motor))
        self.motor_right_pub.publish(Float32(data=right_motor))

    def velocity_to_motors(self, linear_vel, angular_vel):
        """
        Convert linear and angular velocity to left/right motor commands
        Uses differential drive kinematics
        """
        # Differential drive: v_left = v - w*L/2, v_right = v + w*L/2
        # Where v = linear velocity, w = angular velocity, L = wheelbase

        v_left = linear_vel - (angular_vel * self.wheelbase / 2.0)
        v_right = linear_vel + (angular_vel * self.wheelbase / 2.0)

        # Convert velocity (m/s) to motor command (PWM 0-255)
        # Assuming max velocity corresponds to max motor command
        max_vel = self.get_parameter("pid.max_linear_velocity").value

        left_motor = (v_left / max_vel) * self.max_motor_cmd
        right_motor = (v_right / max_vel) * self.max_motor_cmd

        # Clamp to motor limits
        left_motor = max(min(left_motor, self.max_motor_cmd), -self.max_motor_cmd)
        right_motor = max(min(right_motor, self.max_motor_cmd), -self.max_motor_cmd)

        return left_motor, right_motor

    def send_motor_commands(self, left_motor, right_motor):
        """
        Send motor commands via CAN
        CAN ID 0x320: Motor commands
        Bytes 0-3: left_motor (float32)
        Bytes 4-7: right_motor (float32)
        """
        try:
            motor_data = struct.pack("<ff", left_motor, right_motor)
            msg = can.Message(
                arbitration_id=0x320,
                data=motor_data,
                is_extended_id=False
            )
            self.bus.send(msg)
        except Exception as e:
            self.get_logger().error(f"Failed to send motor commands: {e}")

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
        msg.data = [
            self.x_length / 1000.0,
            self.y_length / 1000.0,
        ]
        self.distance_pub.publish(msg)

    def publish_odometry(self):
        """Publish full odometry with velocity"""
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
        # Send stop command
        if self.control_enabled:
            self.send_motor_commands(0.0, 0.0)

        if hasattr(self, 'bus') and self.bus:
            self.bus.shutdown()
            self.get_logger().info("CAN bus closed")


def main(args=None):
    rclpy.init(args=args)
    node = CanFusionOdomWithPID()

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
