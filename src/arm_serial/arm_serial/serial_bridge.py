#!/usr/bin/env python3

import math
import serial

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


class SerialBridge(Node):

    def __init__(self):

        super().__init__('serial_bridge')

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )

        self.ser = serial.Serial(
            '/dev/ttyACM0',
            115200,
            timeout=1
        )

    def joint_callback(self, msg):

        angles_deg = []

        for angle_rad in msg.position:

            # Convert radians to degrees
            # Add +90 because servos center at 90°
            deg = int(math.degrees(angle_rad)) + 90

            # Keep values inside servo limits
            deg = max(0, min(180, deg))

            angles_deg.append(deg)

        # Ensure we always send 5 values
        while len(angles_deg) < 5:
            angles_deg.append(90)

        # Convert list to serial string
        data = ",".join(map(str, angles_deg[:5])) + "\n"

        # Send to Arduino
        self.ser.write(data.encode())

        self.get_logger().info(f"Sent: {data.strip()}")


def main(args=None):

    rclpy.init(args=args)

    node = SerialBridge()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()