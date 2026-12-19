#!/usr/bin/env python3
"""
CAN Fusion Odometry ROS2 Node
Reads encoder and IMU data from ESP32 via CAN bus (can0)
Provides sensor fusion odometry from dual encoders + IMU
"""

import struct
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Header
import math

try:
    import can
except ImportError:
    print("ERROR: python-can not installed. Install with: pip install python-can")
    exit(1)


class CanFusionOdomNode(Node):
    def __init__(self):
        super().__init__("can_fusion_odom_node")

        # Parameters
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("can_bitrate", 500000)  # From GUIDE.md: 500 kbit/s default
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("publish_rate", 100.0)  # ESP32 sends at 100 Hz

        self.can_interface = self.get_parameter("can_interface").value
        self.can_bitrate = self.get_parameter("can_bitrate").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate = self.get_parameter("publish_rate").value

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
            self.get_logger().error("Make sure can0 is up: sudo ip link set can0 type can bitrate 500000 && sudo ip link set can0 up")
            raise

        # Data storage
        self.x = 0.0              # mm
        self.y = 0.0              # mm
        self.x_length = 0.0       # mm
        self.y_length = 0.0       # mm
        self.length = 0.0         # mm (forward distance, from 0x312)
        self.currentLength = 0.0  # mm (current forward distance, from 0x312)
        self.yaw = 0.0            # degrees (from 0x313)
        self.circle = 0           # full rotations (from 0x313)

        self.last_update_time = self.get_clock().now()

        # Publishers
        self.pose_pub = self.create_publisher(Pose2D, "pose", 10)
        self.distance_pub = self.create_publisher(Float32MultiArray, "distance", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom_raw", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)

        # Timer for CAN reading
        self.create_timer(0.001, self.read_can_callback)  # Read CAN at 1kHz

        self.get_logger().info(f"CAN Fusion Odometry node started - listening on {self.can_interface}")
        self.get_logger().info("Waiting for CAN frames: 0x310 (pose), 0x311 (distance), 0x312 (forward), 0x313 (imu)")

    def read_can_callback(self):
        """Read CAN messages (non-blocking)"""
        msg = self.bus.recv(timeout=0.0)  # Non-blocking

        if msg is not None:
            self.process_can_message(msg)

    def process_can_message(self, msg):
        """Process received CAN message based on ID"""
        can_id = msg.arbitration_id
        data = msg.data

        if can_id == 0x310 and len(data) == 8:
            # Position: x (float32), y (float32)
            self.x, self.y = struct.unpack("<ff", data)
            self.publish_pose()
            self.publish_odometry()

        elif can_id == 0x311 and len(data) == 8:
            # Distance: x_length (float32), y_length (float32)
            self.x_length, self.y_length = struct.unpack("<ff", data)
            self.publish_distance()

        elif can_id == 0x312 and len(data) == 8:
            # Forward distance: length (float32), currentLength (float32)
            self.length, self.currentLength = struct.unpack("<ff", data)
            # Note: This frame is not yet implemented in ESP32 (reserved)

        elif can_id == 0x313 and len(data) == 8:
            # IMU: yaw (float32), circle (float32)
            yaw_raw, circle_raw = struct.unpack("<ff", data)
            self.yaw = yaw_raw
            self.circle = int(circle_raw)
            self.publish_imu()
            # Note: This frame is not yet implemented in ESP32 (reserved)

    def publish_pose(self):
        """Publish 2D pose (x, y, theta)"""
        msg = Pose2D()
        msg.x = self.x / 1000.0  # Convert mm to meters
        msg.y = self.y / 1000.0  # Convert mm to meters
        msg.theta = math.radians(self.yaw)  # Convert degrees to radians

        self.pose_pub.publish(msg)

    def publish_distance(self):
        """Publish distance traveled"""
        msg = Float32MultiArray()
        msg.data = [
            self.x_length / 1000.0,  # Convert mm to meters
            self.y_length / 1000.0,  # Convert mm to meters
        ]

        self.distance_pub.publish(msg)

    def publish_odometry(self):
        """Publish full odometry message"""
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = self.frame_id

        # Position (convert mm to m)
        msg.pose.pose.position.x = self.x / 1000.0
        msg.pose.pose.position.y = self.y / 1000.0
        msg.pose.pose.position.z = 0.0

        # Orientation (quaternion from yaw)
        yaw_rad = math.radians(self.yaw)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        # Velocity (not calculated yet - would need dt and previous position)
        # TODO: Calculate velocity from position changes
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = 0.0

        self.odom_pub.publish(msg)

    def publish_imu(self):
        """Publish IMU orientation data"""
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"

        # Only orientation is available from 0x313
        # Calculate continuous yaw from circle count
        yaw_continuous = self.circle * 360.0 + self.yaw
        yaw_rad = math.radians(yaw_continuous)

        # Convert to quaternion (assuming yaw only, no roll/pitch from encoders)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = math.sin(yaw_rad / 2.0)
        msg.orientation.w = math.cos(yaw_rad / 2.0)

        # Covariance (unknown - set to -1 to indicate no data)
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity_covariance[0] = -1.0
        msg.linear_acceleration_covariance[0] = -1.0

        self.imu_pub.publish(msg)

    def shutdown(self):
        """Clean shutdown"""
        if hasattr(self, 'bus') and self.bus:
            self.bus.shutdown()
            self.get_logger().info("CAN bus closed")


def main(args=None):
    rclpy.init(args=args)

    node = CanFusionOdomNode()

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
