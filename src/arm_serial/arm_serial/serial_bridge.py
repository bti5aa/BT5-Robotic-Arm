#!/usr/bin/env python3
"""
ROS 2 -> Arduino Uno + PCA9685 serial bridge for the BT5 robotic arm.

Fixes over the original prototype:
- Maps joints strictly by msg.name (joint1..joint5), never assuming order
- Configurable port, baud, send rate, deadband, offsets, directions, and limits
- Rate-limited so it never overflows the Arduino Uno serial buffer
- Auto-reconnect if USB is unplugged/replugged, clean shutdown on Ctrl+C
- Optional 6th channel for gripper servo (PCA9685 channel 5)
"""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    serial = None
    HAS_SERIAL = False


JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5"]


class SerialBridge(Node):
    def __init__(self):
        super().__init__("serial_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("topic", "/joint_states")
        self.declare_parameter("rate_hz", 25.0)
        self.declare_parameter("deadband_deg", 0.5)
        self.declare_parameter("offsets_deg", [90.0, 90.0, 90.0, 90.0, 90.0])
        self.declare_parameter("directions", [1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter("min_deg", [0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("max_deg", [180.0, 180.0, 180.0, 180.0, 180.0])
        self.declare_parameter("send_gripper", True)
        self.declare_parameter("gripper_deg", 90.0)

        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.topic = str(self.get_parameter("topic").value)
        self.min_dt = 1.0 / max(1.0, float(self.get_parameter("rate_hz").value))
        self.deadband_deg = float(self.get_parameter("deadband_deg").value)
        self.offsets_deg = [float(x) for x in self.get_parameter("offsets_deg").value]
        self.directions = [float(x) for x in self.get_parameter("directions").value]
        self.min_deg = [float(x) for x in self.get_parameter("min_deg").value]
        self.max_deg = [float(x) for x in self.get_parameter("max_deg").value]
        self.send_gripper = bool(self.get_parameter("send_gripper").value)
        self.gripper_deg = float(self.get_parameter("gripper_deg").value)

        self.ser = None
        self.last_send_time = 0.0
        self.last_sent_deg = None
        self.last_reconnect_attempt = 0.0

        if not HAS_SERIAL:
            self.get_logger().error(
                "pyserial is not installed. Run: sudo apt install python3-serial"
            )
        else:
            self._connect_serial()

        self.subscription = self.create_subscription(
            JointState, self.topic, self.joint_callback, 10
        )
        self.get_logger().info(
            f"SerialBridge listening on '{self.topic}' -> {self.port} @ {self.baud} baud"
        )

    def _connect_serial(self):
        if not HAS_SERIAL:
            return
        now = time.monotonic()
        if now - self.last_reconnect_attempt < 2.0:
            return
        self.last_reconnect_attempt = now
        try:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1, write_timeout=0.2)
            # Arduino Uno resets when serial opens; wait briefly for bootloader
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.get_logger().info(f"Connected to Arduino on {self.port}")
        except Exception as exc:
            self.ser = None
            self.get_logger().warn(f"Serial open failed on {self.port}: {exc}")

    def _rad_to_servo_deg(self, angle_rad: float, idx: int) -> float:
        deg = self.offsets_deg[idx] + self.directions[idx] * math.degrees(angle_rad)
        return max(self.min_deg[idx], min(self.max_deg[idx], deg))

    def joint_callback(self, msg: JointState):
        now = time.monotonic()
        if now - self.last_send_time < self.min_dt:
            return

        name_to_pos = dict(zip(msg.name, msg.position))
        if not all(n in name_to_pos for n in JOINT_NAMES):
            # Ignore partial joint states missing any arm joint
            return

        angles_deg = [
            round(self._rad_to_servo_deg(name_to_pos[name], i), 1)
            for i, name in enumerate(JOINT_NAMES)
        ]

        if self.send_gripper:
            g_deg = max(0.0, min(180.0, self.gripper_deg))
            angles_deg.append(round(g_deg, 1))

        # Skip redundant identical frames (reduces servo jitter & serial traffic)
        if self.last_sent_deg is not None:
            max_diff = max(abs(a - b) for a, b in zip(angles_deg, self.last_sent_deg))
            if max_diff < self.deadband_deg:
                return

        if self.ser is None or not self.ser.is_open:
            self._connect_serial()
            if self.ser is None:
                return

        line = ",".join(f"{a:.1f}" for a in angles_deg) + "\n"
        try:
            self.ser.write(line.encode("ascii"))
            self.last_send_time = now
            self.last_sent_deg = angles_deg
            self.get_logger().debug(f"Sent: {line.strip()}")
        except Exception as exc:
            self.get_logger().warn(f"Serial write error: {exc}; will reconnect.")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def close(self):
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
