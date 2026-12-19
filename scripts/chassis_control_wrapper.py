#!/usr/bin/env python3
"""
Simple ROS2 wrapper for chassis_control (FIXED)
Subscribes to /chassis/cmd_vel and forwards to chassis_control

Fixes applied:
- Use time.monotonic() instead of time.time()
- Proper exception handling
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import socket
import json
import time


class ChassisControlROS2Wrapper(Node):
    def __init__(self):
        super().__init__('chassis_control_wrapper')

        # Parameters
        self.declare_parameter('cmd_topic', '/chassis/cmd_vel')
        self.declare_parameter('chassis_host', '127.0.0.1')
        self.declare_parameter('chassis_port', 9001)
        self.declare_parameter('timeout', 0.5)  # Command timeout in seconds

        cmd_topic = self.get_parameter('cmd_topic').value
        self.chassis_host = self.get_parameter('chassis_host').value
        self.chassis_port = self.get_parameter('chassis_port').value
        self.timeout = self.get_parameter('timeout').value

        # UDP socket to chassis_control
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Current command
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = time.monotonic()  # Use monotonic time

        # Subscribe to velocity commands
        self.subscription = self.create_subscription(
            Twist,
            cmd_topic,
            self.cmd_vel_callback,
            10
        )

        # Timer to send commands at fixed rate and handle timeout
        self.create_timer(0.02, self.send_command_callback)  # 50 Hz

        self.get_logger().info(f'Chassis control wrapper started')
        self.get_logger().info(f'Subscribing to: {cmd_topic}')
        self.get_logger().info(f'Forwarding to: {self.chassis_host}:{self.chassis_port}')

    def cmd_vel_callback(self, msg):
        """Receive velocity commands"""
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd_time = time.monotonic()  # Use monotonic time

    def send_command_callback(self):
        """Send command to chassis_control at fixed rate"""
        # Check timeout
        time_since_cmd = time.monotonic() - self.last_cmd_time
        if time_since_cmd > self.timeout:
            # Stop if no command received
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx, vy, wz = self.vx, self.vy, self.wz

        # Send via UDP to chassis_control
        try:
            cmd = {
                "vx": vx,
                "vy": vy,
                "wz": wz
            }
            self.sock.sendto(
                json.dumps(cmd).encode(),
                (self.chassis_host, self.chassis_port)
            )
        except Exception as e:  # Proper exception handling
            self.get_logger().error(f'Failed to send command: {e}')

    def shutdown(self):
        """Clean shutdown - send stop command"""
        try:
            cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            self.sock.sendto(
                json.dumps(cmd).encode(),
                (self.chassis_host, self.chassis_port)
            )
        except Exception as e:
            self.get_logger().warn(f'Failed to send stop: {e}')
        finally:
            self.sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = ChassisControlROS2Wrapper()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
