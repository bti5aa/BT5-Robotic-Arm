#!/usr/bin/env python3
"""Sequential-IK letter drawing for the BT5 MoveIt mock simulation.

Execution is refused unless robot_state_publisher confirms
mock_components/GenericSystem in the loaded robot description.
"""
from __future__ import annotations

import copy
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient

import tf2_ros
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    DisplayTrajectory,
    MoveItErrorCodes,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_drawing.letter_paths import LETTER_STROKES, validate_text

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5")


class LetterDrawingSimulation(Node):
    def __init__(self):
        super().__init__("letter_drawing_simulation")

        self.declare_parameter("letter", "LETTER_Y")
        self.declare_parameter("letter_width_mm", 10.0)
        self.declare_parameter("letter_height_mm", 10.0)
        self.declare_parameter("pen_lift_mm", 1.0)
        self.declare_parameter("cartesian_step_mm", 0.5)
        self.declare_parameter("ik_timeout_sec", 0.5)
        self.declare_parameter("max_joint_step_rad", 0.45)
        self.declare_parameter("max_joint_speed_rad_s", 0.35)

        self.joint_state = None
        self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.execute_client = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )
        self.display_pub = self.create_publisher(
            DisplayTrajectory, "/display_planned_path", 10
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.description_client = AsyncParameterClient(
            self, "/robot_state_publisher"
        )

    def _joint_state_callback(self, msg):
        self.joint_state = msg

    def _wait_future(self, future, timeout, label):
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=timeout
        )
        if not future.done():
            raise TimeoutError(f"Timed out waiting for {label} ({timeout:.1f}s)")
        if future.exception() is not None:
            raise RuntimeError(f"{label} failed: {future.exception()}")
        return future.result()

    def _verify_mock_hardware(self):
        self.get_logger().info("Verifying mock ros2_control hardware...")
        if not self.description_client.wait_for_services(timeout_sec=30.0):
            raise RuntimeError(
                "Cannot inspect /robot_state_publisher robot_description. "
                "Start the repository demo launch and try again."
            )
        params = self._wait_future(
            self.description_client.get_parameters(["robot_description"]),
            15.0,
            "robot_description parameter",
        )
        description = params.values[0].string_value if params.values else ""
        if (
            not isinstance(description, str)
            or "mock_components/GenericSystem" not in description
        ):
            raise RuntimeError(
                "SAFETY STOP: execution is allowed only with "
                "mock_components/GenericSystem. Mock hardware was not "
                "confirmed, so no trajectory was sent."
            )
        self.get_logger().info(
            "Mock hardware confirmed. Physical hardware execution is blocked."
        )

    def _wait_for_inputs(self):
        self.get_logger().info("Waiting for /compute_ik...")
        if not self.ik_client.wait_for_service(timeout_sec=60.0):
            raise RuntimeError("/compute_ik is unavailable; is MoveIt running?")

        self.get_logger().info("Waiting for /execute_trajectory...")
        if not self.execute_client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError(
                "/execute_trajectory is unavailable; is move_group running?"
            )

        self.get_logger().info("Waiting for joint states...")
        for _ in range(150):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.joint_state is not None:
                if all(name in self.joint_state.name for name in ARM_JOINTS):
                    break
        if self.joint_state is None or not all(
            name in self.joint_state.name for name in ARM_JOINTS
        ):
            raise RuntimeError("Joint states are missing one or more arm joints")

        self.get_logger().info("Waiting for base_link -> gripper TF...")
        transform = None
        for _ in range(150):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                transform = self.tf_buffer.lookup_transform(
                    "base_link", "gripper", rclpy.time.Time()
                ).transform
                break
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ):
                continue
        if transform is None:
            raise RuntimeError("TF base_link -> gripper is unavailable")
        return transform

    @staticmethod
    def _joint_map(joint_state):
        return dict(zip(joint_state.name, joint_state.position))

    @staticmethod
    def _make_pose(x, y, z, orientation):
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation = copy.deepcopy(orientation)
        return pose

    @staticmethod
    def _interpolate(start, end, max_step):
        delta = [end[i] - start[i] for i in range(3)]
        distance = math.sqrt(sum(value * value for value in delta))
        count = max(1, math.ceil(distance / max_step))
        for index in range(1, count + 1):
            ratio = index / count
            yield tuple(start[i] + delta[i] * ratio for i in range(3))

    def _make_segments(self, letter, transform):
        width = float(self.get_parameter("letter_width_mm").value) / 1000.0
        height = float(self.get_parameter("letter_height_mm").value) / 1000.0
        lift = float(self.get_parameter("pen_lift_mm").value) / 1000.0
        if min(width, height, lift) <= 0.0:
            raise ValueError("Letter width, height and pen lift must be positive")

        cx = transform.translation.x
        cy = transform.translation.y
        cz = transform.translation.z
        orientation = transform.rotation

        def xy(point, z):
            u, v = point
            return (
                cx + (u - 0.5) * width,
                cy + (v - 0.5) * height,
                z,
            )

        segments = [("Initial safety lift", (cx, cy, cz + lift))]
        for stroke_index, stroke in enumerate(LETTER_STROKES[letter], start=1):
            if not stroke:
                continue
            first = xy(stroke[0], cz)
            segments.append((
                f"Stroke {stroke_index}: move above start",
                (first[0], first[1], cz + lift),
            ))
            segments.append((f"Stroke {stroke_index}: lower", first))
            for point_index, point in enumerate(stroke[1:], start=2):
                segments.append((
                    f"Stroke {stroke_index}: draw point {point_index}",
                    xy(point, cz),
                ))
            last = segments[-1][1]
            segments.append((
                f"Stroke {stroke_index}: lift",
                (last[0], last[1], cz + lift),
            ))
        return segments, (cx, cy, cz), orientation

    def _solve_ik(self, state, pose, sample_number):
        configured_timeout = float(
            self.get_parameter("ik_timeout_sec").value
        )
        timeouts = (configured_timeout, max(1.0, configured_timeout * 2.0))

        for attempt, solver_timeout in enumerate(timeouts, start=1):
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = "arm"
            ik.ik_link_name = "gripper"
            ik.avoid_collisions = True
            ik.timeout = Duration(seconds=solver_timeout).to_msg()
            ik.robot_state = copy.deepcopy(state)
            ik.robot_state.is_diff = False
            ik.pose_stamped.header.frame_id = "base_link"
            ik.pose_stamped.header.stamp = self.get_clock().now().to_msg()
            ik.pose_stamped.pose = copy.deepcopy(pose)

            response = self._wait_future(
                self.ik_client.call_async(request),
                solver_timeout + 5.0,
                f"IK sample {sample_number}",
            )
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                return response.solution
            if attempt == len(timeouts):
                raise RuntimeError(
                    f"IK failed at sample {sample_number}; "
                    f"MoveIt error code={response.error_code.val}. "
                    "No trajectory was executed."
                )
            self.get_logger().warning(
                f"IK sample {sample_number} failed on attempt {attempt}; "
                "retrying with a longer timeout."
            )
        raise RuntimeError(f"IK failed at sample {sample_number}")

    def _merge_solution(self, seed, solution):
        merged = copy.deepcopy(seed)
        names = list(merged.joint_state.name)
        positions = list(merged.joint_state.position)
        solved = self._joint_map(solution.joint_state)

        for name in ARM_JOINTS:
            if name not in solved or name not in names:
                raise RuntimeError(f"IK state is missing required joint {name}")
            positions[names.index(name)] = solved[name]

        merged.joint_state.position = positions
        merged.is_diff = False
        return merged

    def _build_trajectory(self, start_state, current_xyz, orientation, segments):
        step = float(self.get_parameter("cartesian_step_mm").value) / 1000.0
        max_joint_step = float(self.get_parameter("max_joint_step_rad").value)
        max_joint_speed = float(
            self.get_parameter("max_joint_speed_rad_s").value
        )
        if min(step, max_joint_step, max_joint_speed) <= 0.0:
            raise ValueError("Sampling step and joint safety limits must be positive")

        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(ARM_JOINTS)
        state = copy.deepcopy(start_state)
        previous_xyz = current_xyz
        previous_positions = self._joint_map(state.joint_state)
        elapsed = 0.0
        sample_number = 0

        for segment_name, target_xyz in segments:
            self.get_logger().info(f"Planning: {segment_name}")
            for xyz in self._interpolate(previous_xyz, target_xyz, step):
                sample_number += 1
                pose = self._make_pose(*xyz, orientation)
                solution = self._solve_ik(state, pose, sample_number)
                next_state = self._merge_solution(state, solution)
                next_positions = self._joint_map(next_state.joint_state)

                deltas = [
                    abs(next_positions[name] - previous_positions[name])
                    for name in ARM_JOINTS
                ]
                max_delta = max(deltas)
                if max_delta > max_joint_step:
                    raise RuntimeError(
                        f"Safety stop at sample {sample_number}: joint jump "
                        f"{max_delta:.3f} rad exceeds {max_joint_step:.3f} rad. "
                        "No trajectory was executed."
                    )

                point = JointTrajectoryPoint()
                point.positions = [next_positions[name] for name in ARM_JOINTS]
                elapsed += max(0.08, max_delta / max_joint_speed)
                point.time_from_start = Duration(seconds=elapsed).to_msg()
                trajectory.joint_trajectory.points.append(point)

                state = next_state
                previous_positions = next_positions
                previous_xyz = xyz

                if sample_number % 10 == 0:
                    self.get_logger().info(
                        f"Solved {sample_number} Cartesian samples"
                    )

        if not trajectory.joint_trajectory.points:
            raise RuntimeError("Generated trajectory is empty")
        self.get_logger().info(
            f"IK complete: {sample_number} samples, "
            f"{len(trajectory.joint_trajectory.points)} trajectory points."
        )
        return trajectory

    def _execute_simulation(self, trajectory, start_state):
        display = DisplayTrajectory()
        display.trajectory_start = copy.deepcopy(start_state)
        display.trajectory.append(copy.deepcopy(trajectory))
        self.display_pub.publish(display)

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        goal.trajectory_start = start_state

        self.get_logger().info("Executing the complete trajectory on mock hardware...")
        goal_handle = self._wait_future(
            self.execute_client.send_goal_async(goal),
            30.0,
            "ExecuteTrajectory goal response",
        )
        if not goal_handle.accepted:
            raise RuntimeError("MoveIt rejected the simulated trajectory")

        wrapped = self._wait_future(
            goal_handle.get_result_async(),
            180.0,
            "mock trajectory execution",
        )
        if wrapped.result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                "Mock execution failed; "
                f"MoveIt error code={wrapped.result.error_code.val}"
            )
        self.get_logger().info(
            "SIMULATION COMPLETE: the arm finished the letter in RViz."
        )

    def run(self):
        letter_value = str(self.get_parameter("letter").value).strip()\n        # Prefix avoids YAML's legacy Y/N boolean coercion in ROS launch params.\n        if letter_value.upper().startswith("LETTER_"):\n            letter_value = letter_value[len("LETTER_"):]\n        text = validate_text(letter_value)
        if len(text) != 1:
            raise ValueError("Draw one letter per run")
        letter = text[0]

        self._verify_mock_hardware()
        transform = self._wait_for_inputs()

        start_state = RobotState()
        start_state.joint_state = copy.deepcopy(self.joint_state)
        start_state.is_diff = False

        segments, current_xyz, orientation = self._make_segments(
            letter, transform
        )
        self.get_logger().info(
            f"Drawing {letter}: "
            f"{self.get_parameter('letter_width_mm').value:.1f} x "
            f"{self.get_parameter('letter_height_mm').value:.1f} mm; "
            f"pen lift {self.get_parameter('pen_lift_mm').value:.1f} mm."
        )
        self.get_logger().info(
            "Planning the entire letter first. No partial trajectory will execute."
        )

        trajectory = self._build_trajectory(
            start_state, current_xyz, orientation, segments
        )

        # Re-check the mock-only guard immediately before execution.
        self._verify_mock_hardware()
        self._execute_simulation(trajectory, start_state)


def main(args=None):
    rclpy.init(args=args)
    node = LetterDrawingSimulation()
    try:
        node.run()
    except Exception as error:
        node.get_logger().error(str(error))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
