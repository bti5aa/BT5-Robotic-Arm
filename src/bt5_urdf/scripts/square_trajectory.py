#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5"
]


# ============================================================
# Larger and clearer square trajectory
# ============================================================

SQUARE_CORNERS = [

    [0.0,   0.3,  -0.5,  0.2,  0.0],   # corner 1

    [0.0,   0.9,  -0.5,  0.2,  0.0],   # corner 2

    [0.8,   0.9,  -0.5,  0.2,  0.0],   # corner 3

    [0.8,   0.3,  -0.5,  0.2,  0.0],   # corner 4

    [0.0,   0.3,  -0.5,  0.2,  0.0],   # back to start

]


class SquareTrajectory(Node):

    def __init__(self):

        super().__init__("square_trajectory")

        self.publisher = self.create_publisher(
            JointState,
            "/joint_states",
            10
        )

        self.get_logger().info(
            "Square trajectory node started"
        )

    def publish_pose(self, positions):

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = JOINT_NAMES

        msg.position = positions

        self.publisher.publish(msg)

    def run(self):

        while rclpy.ok():

            for i, corner in enumerate(
                SQUARE_CORNERS
            ):

                self.get_logger().info(
                    f"Moving to corner {i+1}"
                )

                start_time = time.time()

                # ---------------------------------
                # Hold each corner for 3 seconds
                # ---------------------------------

                while (
                    time.time() - start_time
                    < 3.0
                ):

                    self.publish_pose(corner)

                    rclpy.spin_once(
                        self,
                        timeout_sec=0.01
                    )

                    time.sleep(0.02)


def main():

    rclpy.init()

    node = SquareTrajectory()

    try:

        node.run()

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":

    main()
