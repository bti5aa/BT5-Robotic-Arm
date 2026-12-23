#!/usr/bin/env python3
"""
Cartesian drawing & trajectory controller for the BT5 5-DOF Robotic Arm.

Features:
- Loads exact kinematics directly from bt5_urdf/urdf/robot.urdf
- Damped least-squares position + pen-direction IK targeting `tool_tip` with
  servo-safe joint limits ([-1.53, +1.53] rad, inside 0..180 deg servos)
- Smooth, big Cartesian shapes with pen-up/pen-down retract motions:
    circle, square, y, m, h, ymh, all, home
- Works in TWO modes:
    --mode controller (default): sends FollowJointTrajectory goals to
        /arm_controller/follow_joint_trajectory (works with MoveIt demo,
        Gazebo Harmonic, and combined Gazebo + MoveIt!)
    --mode moveit: validates & executes through MoveIt 2 services/actions
        (/compute_ik + /execute_trajectory)
- Publishes vivid RViz MarkerArray drawing board & animated pen trail on
  /drawing_markers (Transient Local QoS)
- Can export exact PROGMEM servo tables for Arduino Uno + PCA9685 via
  --export-arduino <output.h>
"""

import argparse
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import Point, PoseStamped
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import RobotTrajectory
    from moveit_msgs.srv import GetPositionIK
    from sensor_msgs.msg import JointState
    from std_msgs.msg import ColorRGBA
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from visualization_msgs.msg import Marker, MarkerArray
    HAS_ROS = True
except ImportError:
    HAS_ROS = False


JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5"]
SERVO_SAFE_LIMIT = 1.53  # radians (~87.7 deg around 90 deg servo center)


# ============================================================
# Exact URDF Forward & Inverse Kinematics
# ============================================================

def rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: np.ndarray, theta: float) -> np.ndarray:
    a = axis / np.linalg.norm(axis)
    K = np.array([
        [0.0, -a[2], a[1]],
        [a[2], 0.0, -a[0]],
        [-a[1], a[0], 0.0],
    ])
    return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def find_urdf_path() -> str:
    if get_package_share_directory is not None:
        try:
            share = get_package_share_directory("bt5_urdf")
            cand = os.path.join(share, "urdf", "robot.urdf")
            if os.path.exists(cand):
                return cand
        except Exception:
            pass
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, "..", "urdf", "robot.urdf"),
        os.path.join(here, "..", "share", "bt5_urdf", "urdf", "robot.urdf"),
        "/mnt/d/BT5-Robotic-Arm-main/BT5-Robotic-Arm-main/src/bt5_urdf/urdf/robot.urdf",
    ]
    for c in candidates:
        if os.path.exists(c):
            return os.path.abspath(c)
    raise FileNotFoundError("Could not locate bt5_urdf/urdf/robot.urdf")


class BT5Kinematics:
    """Exact FK/IK solver loaded directly from bt5_urdf/urdf/robot.urdf."""

    def __init__(self, urdf_path: str | None = None):
        self.urdf_path = urdf_path or find_urdf_path()
        tree = ET.parse(self.urdf_path)
        root = tree.getroot()

        self.chain = []
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = np.array([float(x) for x in o.attrib.get("xyz", "0 0 0").split()])
            rpy = [float(x) for x in o.attrib.get("rpy", "0 0 0").split()]
            T_origin = np.eye(4)
            T_origin[:3, :3] = rpy_to_mat(*rpy)
            T_origin[:3, 3] = xyz
            ax_el = j.find("axis")
            axis = (
                np.array([float(x) for x in ax_el.attrib.get("xyz", "0 0 1").split()])
                if ax_el is not None else np.array([0.0, 0.0, 1.0])
            )
            axis = axis / np.linalg.norm(axis)
            self.chain.append({
                "name": j.attrib["name"],
                "type": j.attrib["type"],
                "child": j.find("child").attrib["link"],
                "T_origin": T_origin,
                "axis": axis,
            })

        # Compute zero-pose reference frame for drawing board
        frames0 = self.fk_frames(np.zeros(5))
        self.j1_pos = frames0["Link_1"][:3, 3].copy()
        tip0 = frames0["tool_tip"][:3, 3].copy()
        fwd_xy = tip0[:2] - self.j1_pos[:2]
        fwd_xy /= np.linalg.norm(fwd_xy)
        # u_right = fwd x up => reads left-to-right when viewed from behind arm
        right_xy = np.array([fwd_xy[1], -fwd_xy[0]])

        self.fwd = np.array([fwd_xy[0], fwd_xy[1], 0.0])
        self.right = np.array([right_xy[0], right_xy[1], 0.0])
        self.up = np.array([0.0, 0.0, 1.0])

        # Vertical board center (matches bt5_world.sdf visual whiteboard)
        self.board_dist = 0.240
        self.board_z = self.j1_pos[2] + 0.175  # ~0.224 m above world Z=0
        self.board_center = (
            np.array([self.j1_pos[0], self.j1_pos[1], self.board_z])
            + self.board_dist * self.fwd
        )

    def fk_frames(self, q_vec: np.ndarray) -> dict[str, np.ndarray]:
        q_map = {f"joint{i+1}": float(q_vec[i]) for i in range(5)}
        T = np.eye(4)
        out = {"world": T.copy()}
        for item in self.chain:
            T = T @ item["T_origin"]
            if item["type"] == "revolute":
                Tr = np.eye(4)
                Tr[:3, :3] = axis_angle(item["axis"], q_map.get(item["name"], 0.0))
                T = T @ Tr
            out[item["child"]] = T.copy()
        return out

    def fk_tip(self, q_vec: np.ndarray) -> np.ndarray:
        return self.fk_frames(q_vec)["tool_tip"][:3, 3].copy()

    def tool_axis(self, q_vec: np.ndarray) -> np.ndarray:
        # Actual vector from gripper origin to the URDF tool_tip.
        local = np.array([-0.12379, 0.0008, -0.0093], dtype=float)
        local /= np.linalg.norm(local)
        axis = self.fk_frames(q_vec)["gripper"][:3, :3] @ local
        return axis / np.linalg.norm(axis)

    def solve_ik(
        self,
        target: np.ndarray,
        q_init: np.ndarray,
        target_axis: np.ndarray | None = None,
        max_iter: int = 240,
        tol: float = 5e-4,
        axis_tol: float = math.radians(3.0),
        limit: float = SERVO_SAFE_LIMIT,
    ) -> tuple[np.ndarray, float]:
        q = np.array(q_init, dtype=float).copy()
        target = np.asarray(target, dtype=float)
        if target_axis is not None:
            target_axis = np.asarray(target_axis, dtype=float)
            target_axis /= np.linalg.norm(target_axis)
            ref = np.array([0.0, 0.0, 1.0]) if abs(target_axis[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
            basis_u = np.cross(target_axis, ref)
            basis_u /= np.linalg.norm(basis_u)
            basis_v = np.cross(target_axis, basis_u)
        eps = 1e-5
        lam = 0.025
        char_len = 0.12

        def task_error(qv):
            pos_err = target - self.fk_tip(qv)
            if target_axis is None:
                return pos_err, float(np.linalg.norm(pos_err)), 0.0
            axis = self.tool_axis(qv)
            orient_err = np.array([np.dot(target_axis - axis, basis_u),
                                   np.dot(target_axis - axis, basis_v)])
            return np.concatenate((pos_err, char_len * orient_err)), float(np.linalg.norm(pos_err)), float(
                math.acos(float(np.clip(np.dot(axis, target_axis), -1.0, 1.0)))
            )

        for _ in range(max_iter):
            err, pos_norm, ang_norm = task_error(q)
            if pos_norm <= tol and (target_axis is None or ang_norm <= axis_tol):
                return q, pos_norm
            J = np.zeros((len(err), 5))
            for i in range(5):
                q_test = q.copy()
                q_test[i] += eps
                J[:, i] = (task_error(q_test)[0] - err) / eps
            lhs = J.T @ J + (lam * lam) * np.eye(5)
            dq = np.linalg.solve(lhs, J.T @ err)
            dq = np.clip(dq, -0.12, 0.12)
            candidate = np.clip(q + dq, -limit, limit)
            new_err = task_error(candidate)[0]
            if np.linalg.norm(new_err) < np.linalg.norm(err):
                q = candidate
                lam = max(0.004, lam * 0.85)
            else:
                lam = min(0.25, lam * 2.0)

        _, pos_norm, ang_norm = task_error(q)
        if target_axis is not None and (pos_norm > tol or ang_norm > axis_tol):
            raise ValueError(
                f"Pen pose unreachable within safe joint limits: position error={pos_norm*1000:.2f} mm, "
                f"direction error={math.degrees(ang_norm):.2f} deg. No trajectory should be executed."
            )
        return q, pos_norm

    def board_to_world(self, u: float, v: float, depth: float = 0.0, plane: str = "vertical") -> np.ndarray:
        """Convert 2D canvas coords (u=right, v=up/forward, depth=+toward board) to world XYZ."""
        if plane == "horizontal":
            center = np.array([self.j1_pos[0], self.j1_pos[1], 0.16]) + 0.23 * self.fwd
            return center + u * self.right + v * self.fwd - depth * self.up
        return self.board_center + u * self.right + v * self.up + depth * self.fwd


# ============================================================
# Shape Generators (returns list of strokes; each stroke = list of (u, v))
# ============================================================

def lerp_polyline(pts: list[tuple[float, float]], step: float = 0.010) -> list[tuple[float, float]]:
    out = [pts[0]]
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dist = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(dist / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    return out


def make_circle(cx=0.0, cy=0.0, radius=0.09, n_pts=64):
    stroke = [
        (cx + radius * math.cos(2.0 * math.pi * i / n_pts),
         cy + radius * math.sin(2.0 * math.pi * i / n_pts))
        for i in range(n_pts + 1)
    ]
    return [stroke]


def make_square(cx=0.0, cy=0.0, side=0.18, step=0.010):
    h = side / 2.0
    corners = [
        (cx - h, cy - h),
        (cx + h, cy - h),
        (cx + h, cy + h),
        (cx - h, cy + h),
        (cx - h, cy - h),
    ]
    return [lerp_polyline(corners, step=step)]


def make_letter_y(cx=0.0, cy=0.0, w=0.14, h=0.18, step=0.010):
    hw, hh = w / 2.0, h / 2.0
    # Left diagonal down to center fork, then straight down stem
    s1 = lerp_polyline([(cx - hw, cy + hh), (cx, cy), (cx, cy - hh)], step=step)
    # Right diagonal down to fork
    s2 = lerp_polyline([(cx + hw, cy + hh), (cx, cy)], step=step)
    return [s1, s2]


def make_letter_m(cx=0.0, cy=0.0, w=0.16, h=0.18, step=0.010):
    hw, hh = w / 2.0, h / 2.0
    pts = [
        (cx - hw, cy - hh),
        (cx - hw, cy + hh),
        (cx, cy - hh * 0.15),
        (cx + hw, cy + hh),
        (cx + hw, cy - hh),
    ]
    return [lerp_polyline(pts, step=step)]


def make_letter_h(cx=0.0, cy=0.0, w=0.14, h=0.18, step=0.010):
    hw, hh = w / 2.0, h / 2.0
    s1 = lerp_polyline([(cx - hw, cy + hh), (cx - hw, cy - hh)], step=step)
    s2 = lerp_polyline([(cx - hw, cy), (cx + hw, cy)], step=step)
    s3 = lerp_polyline([(cx + hw, cy + hh), (cx + hw, cy - hh)], step=step)
    return [s1, s2, s3]


SHAPE_COLORS = {
    "circle": (0.10, 0.85, 1.00, 1.0),  # Bright Cyan
    "square": (1.00, 0.65, 0.10, 1.0),  # Bright Orange
    "y":      (0.25, 1.00, 0.35, 1.0),  # Bright Lime
    "m":      (1.00, 0.90, 0.15, 1.0),  # Bright Yellow
    "h":      (1.00, 0.25, 0.75, 1.0),  # Bright Magenta
}


def get_shape_strokes(name: str, scale: float = 1.0, plane: str = "vertical"):
    """Return list of dicts: {'label', 'color', 'strokes': [list of (u, v)]}."""
    s = scale
    if plane == "horizontal":
        s *= 0.78  # slightly compact for tabletop plane

    if name == "circle":
        return [{"label": "circle", "color": SHAPE_COLORS["circle"], "strokes": make_circle(0.0, 0.0, 0.09 * s)}]
    if name == "square":
        return [{"label": "square", "color": SHAPE_COLORS["square"], "strokes": make_square(0.0, 0.0, 0.18 * s)}]
    if name == "y":
        return [{"label": "y", "color": SHAPE_COLORS["y"], "strokes": make_letter_y(0.0, 0.0, 0.14 * s, 0.18 * s)}]
    if name == "m":
        return [{"label": "m", "color": SHAPE_COLORS["m"], "strokes": make_letter_m(0.0, 0.0, 0.16 * s, 0.18 * s)}]
    if name == "h":
        return [{"label": "h", "color": SHAPE_COLORS["h"], "strokes": make_letter_h(0.0, 0.0, 0.14 * s, 0.18 * s)}]
    if name == "ymh":
        lw = 0.088 * s
        lh = 0.18 * s
        spacing = 0.125 * s  # total width ~ 34 cm, height 18 cm!
        return [
            {"label": "y", "color": SHAPE_COLORS["y"], "strokes": make_letter_y(-spacing, 0.0, lw, lh)},
            {"label": "m", "color": SHAPE_COLORS["m"], "strokes": make_letter_m(0.0, 0.0, lw * 1.12, lh)},
            {"label": "h", "color": SHAPE_COLORS["h"], "strokes": make_letter_h(+spacing, 0.0, lw, lh)},
        ]
    raise ValueError(f"Unknown shape: {name}")


def build_joint_path(
    kin: BT5Kinematics,
    shape_items: list[dict],
    q_start: np.ndarray,
    plane: str = "vertical",
    retract: float = 0.035,
    speed: float = 1.0,
) -> tuple[list[dict], float]:
    """
    Convert shape strokes into a smooth sequence of joint-space waypoints:
    Each entry: {
        'q': np.ndarray(5),
        't': float (seconds from start),
        'xyz': np.ndarray(3) (achieved FK tip),
        'pen_down': bool,
        'label': str,
        'color': tuple(rgba),
        'stroke_id': int,
    }
    """
    waypoints = []
    q_curr = np.array(q_start, dtype=float).copy()
    t_curr = 0.0
    max_err = 0.0
    stroke_id = 0

    def add_pt(target_xyz: np.ndarray, pen_down: bool, label: str, color, sid: int, min_dt: float = 0.04, speed_scale: float = 1.0):
        nonlocal q_curr, t_curr, max_err
        q_next, err = kin.solve_ik(target_xyz, q_curr, target_axis=(kin.fwd if plane == "vertical" else None))
        max_err = max(max_err, err)
        dq_max = float(np.max(np.abs(q_next - q_curr)))
        # Max safe speed ~ 0.9 rad/s scaled by user --speed
        dt = max(min_dt, dq_max / (0.85 * speed * speed_scale))
        t_curr += dt
        waypoints.append({
            "q": q_next.copy(),
            "t": t_curr,
            "xyz": kin.fk_tip(q_next),
            "pen_down": pen_down,
            "label": label,
            "color": color,
            "stroke_id": sid,
        })
        q_curr = q_next

    for item in shape_items:
        label = item["label"]
        color = item["color"]
        for stroke in item["strokes"]:
            u0, v0 = stroke[0]
            # Approach (pen up, retracted off board)
            p_approach = kin.board_to_world(u0, v0, depth=-retract, plane=plane)
            add_pt(p_approach, False, label, color, stroke_id, min_dt=0.35, speed_scale=0.9)

            # Touch down onto board
            p_start = kin.board_to_world(u0, v0, depth=0.0, plane=plane)
            add_pt(p_start, False, label, color, stroke_id, min_dt=0.22, speed_scale=0.7)

            # Trace stroke (pen down!)
            for (u, v) in stroke:
                p_draw = kin.board_to_world(u, v, depth=0.0, plane=plane)
                add_pt(p_draw, True, label, color, stroke_id, min_dt=0.045, speed_scale=1.0)

            # Lift off board (pen up!)
            u_end, v_end = stroke[-1]
            p_exit = kin.board_to_world(u_end, v_end, depth=-retract, plane=plane)
            add_pt(p_exit, False, label, color, stroke_id, min_dt=0.22, speed_scale=0.8)
            stroke_id += 1

    return waypoints, max_err


def export_arduino_header(output_path: str, kin: BT5Kinematics, scale: float = 1.0):
    """Export PROGMEM C header with exact IK-verified servo angles (0..180 deg) for Arduino Uno."""
    shapes = ["circle", "square", "y", "m", "h", "ymh"]
    lines = [
        "// Auto-generated from bt5_urdf/urdf/robot.urdf by draw_shapes.py",
        "// Servo angles in degrees (0..180, center = 90 deg for joint = 0 rad).",
        "// Stored in PROGMEM to save Arduino Uno SRAM (ATmega328P).",
        "#pragma once",
        "#include <avr/pgmspace.h>",
        "",
        "struct Bt5Waypoint {",
        "  uint8_t j[5];",
        "  uint8_t pen_down;",
        "};",
        "",
    ]

    for name in shapes:
        items = get_shape_strokes(name, scale=scale, plane="vertical")
        # Use slightly coarser sampling on Arduino Uno so flash usage stays small & crisp
        thin_items = []
        for it in items:
            thin_strokes = []
            for st in it["strokes"]:
                if len(st) > 4:
                    # Keep every 2nd or 3rd point plus endpoints
                    stride = 3 if name == "ymh" else (2 if name in ("circle", "square") else 2)
                    ts = st[::stride]
                    if ts[-1] != st[-1]:
                        ts.append(st[-1])
                    thin_strokes.append(ts)
                else:
                    thin_strokes.append(st)
            thin_items.append({"label": it["label"], "color": it["color"], "strokes": thin_strokes})

        wps, max_err = build_joint_path(kin, thin_items, np.zeros(5), plane="vertical", retract=0.035)
        arr_name = f"SHAPE_{name.upper()}"
        lines.append(f"// {name.upper()}: {len(wps)} waypoints, max IK error = {max_err*1000:.2f} mm")
        lines.append(f"const uint16_t {arr_name}_LEN = {len(wps)};")
        lines.append(f"const Bt5Waypoint {arr_name}[] PROGMEM = {{")
        for wp in wps:
            degs = [int(round(max(0.0, min(180.0, math.degrees(a) + 90.0)))) for a in wp["q"]]
            pen = 1 if wp["pen_down"] else 0
            lines.append(f"  {{{{{degs[0]:3d}, {degs[1]:3d}, {degs[2]:3d}, {degs[3]:3d}, {degs[4]:3d}}}, {pen}}},")
        lines.append("};")
        lines.append("")

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Exported Arduino PROGMEM header to: {output_path}")


# ============================================================
# ROS 2 Execution Node
# ============================================================

if HAS_ROS:
    class BT5ShapeDrawer(Node):
        def __init__(self, kin: BT5Kinematics, mode: str = "controller"):
            super().__init__("bt5_shape_drawer")
            self.kin = kin
            self.mode = mode
            self.current_q = np.zeros(5)
            self.have_state = False

            self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

            marker_qos = QoSProfile(
                depth=10,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.marker_pub = self.create_publisher(MarkerArray, "/drawing_markers", marker_qos)

            self.traj_client = ActionClient(
                self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
            )
            if self.mode == "moveit":
                self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
                self.exec_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")

        def _js_cb(self, msg: JointState):
            name_to_pos = dict(zip(msg.name, msg.position))
            if all(n in name_to_pos for n in JOINT_NAMES):
                self.current_q = np.array([name_to_pos[n] for n in JOINT_NAMES], dtype=float)
                self.have_state = True

        def wait_for_ready(self, timeout_sec: float = 15.0) -> bool:
            self.get_logger().info("Waiting for /arm_controller/follow_joint_trajectory ...")
            if self.mode == "moveit":
                if not self.exec_client.wait_for_server(timeout_sec=timeout_sec):
                    self.get_logger().error("MoveIt /execute_trajectory action server not available!")
                    return False
            else:
                if not self.traj_client.wait_for_server(timeout_sec=timeout_sec):
                    self.get_logger().error(
                        "Controller /arm_controller/follow_joint_trajectory not available! "
                        "Launch demo.launch.py, gazebo.launch.py, or gazebo_moveit.launch.py first."
                    )
                    return False
            # Briefly spin to pick up initial joint_states
            end = time.time() + 1.5
            while time.time() < end and not self.have_state:
                rclpy.spin_once(self, timeout_sec=0.05)
            return True

        def clear_markers(self):
            ma = MarkerArray()
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = self.get_clock().now().to_msg()
            m.action = Marker.DELETEALL
            ma.markers.append(m)
            self.marker_pub.publish(ma)

        def publish_board_marker(self, plane: str = "vertical"):
            ma = MarkerArray()
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "drawing_board"
            m.id = 0
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.004
            m.color = ColorRGBA(r=0.75, g=0.85, b=1.0, a=0.55)
            bw, bh = 0.20, 0.13
            corners = [(-bw, -bh), (bw, -bh), (bw, bh), (-bw, bh), (-bw, -bh)]
            for u, v in corners:
                p = self.kin.board_to_world(u, v, depth=0.0, plane=plane)
                m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            ma.markers.append(m)
            self.marker_pub.publish(ma)

        def publish_preview_markers(self, waypoints: list[dict], clear_first: bool = True):
            if clear_first:
                self.clear_markers()
            ma = MarkerArray()
            strokes: dict[int, list[dict]] = {}
            for wp in waypoints:
                if wp["pen_down"]:
                    strokes.setdefault(wp["stroke_id"], []).append(wp)

            for sid, pts in strokes.items():
                if len(pts) < 2:
                    continue
                m = Marker()
                m.header.frame_id = "world"
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns = "drawn_path"
                m.id = sid + 1
                m.type = Marker.LINE_STRIP
                m.action = Marker.ADD
                m.scale.x = 0.009  # bold 9mm line!
                r, g, b, a = pts[0]["color"]
                m.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
                for wp in pts:
                    xyz = wp["xyz"]
                    m.points.append(Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))
                ma.markers.append(m)
            self.marker_pub.publish(ma)

        def execute_waypoints(self, waypoints: list[dict], label: str) -> bool:
            traj = JointTrajectory()
            traj.joint_names = JOINT_NAMES

            # Ensure trajectory starts smoothly at the exact current robot state
            # (required by MoveIt ExecuteTrajectory, which rejects start deviation > 0.01 rad)
            if self.have_state and len(waypoints) > 0:
                start_dev = float(np.max(np.abs(waypoints[0]["q"] - self.current_q)))
                if start_dev > 0.002:
                    t_offset = max(0.35, start_dev / 0.85)
                    start_wp = {
                        "q": self.current_q.copy(),
                        "t": 0.0,
                        "xyz": self.kin.fk_tip(self.current_q),
                        "pen_down": False,
                        "label": label,
                        "color": waypoints[0]["color"],
                        "stroke_id": -1,
                    }
                    shifted = [start_wp]
                    for w in waypoints:
                        wc = dict(w)
                        wc["t"] = w["t"] + t_offset
                        shifted.append(wc)
                    waypoints = shifted

            # Compute smooth finite-difference velocities
            n = len(waypoints)
            qs = [wp["q"] for wp in waypoints]
            ts = [wp["t"] for wp in waypoints]

            for i, wp in enumerate(waypoints):
                pt = JointTrajectoryPoint()
                pt.positions = [float(x) for x in qs[i]]
                if 0 < i < n - 1:
                    dt = max(1e-3, ts[i + 1] - ts[i - 1])
                    vel = (qs[i + 1] - qs[i - 1]) / dt
                else:
                    vel = np.zeros(5)
                pt.velocities = [float(v) for v in np.clip(vel, -1.8, 1.8)]
                sec = int(ts[i])
                nsec = int((ts[i] - sec) * 1e9)
                pt.time_from_start.sec = sec
                pt.time_from_start.nanosec = nsec
                traj.points.append(pt)

            self.get_logger().info(
                f"Executing '{label}' ({n} waypoints, {ts[-1]:.1f}s) via {self.mode} mode..."
            )

            if self.mode == "moveit":
                goal = ExecuteTrajectory.Goal()
                goal.trajectory = RobotTrajectory(joint_trajectory=traj)
                send_future = self.exec_client.send_goal_async(goal)
                rclpy.spin_until_future_complete(self, send_future)
                goal_handle = send_future.result()
                if not goal_handle or not goal_handle.accepted:
                    self.get_logger().error("MoveIt rejected trajectory!")
                    return False
                res_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, res_future)
                res = res_future.result()
                ok = res is not None and res.result.error_code.val == 1
                self.get_logger().info(f"MoveIt execution {'SUCCEEDED' if ok else 'FINISHED (code=' + str(res.result.error_code.val if res else -1) + ')'}")
                return ok

            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            send_future = self.traj_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if not goal_handle or not goal_handle.accepted:
                self.get_logger().error("arm_controller rejected trajectory!")
                return False

            # Live animated trail while robot executes
            t0 = time.time()
            res_future = goal_handle.get_result_async()
            live_marker_id = 100
            drawn_strokes: dict[int, list[dict]] = {}
            idx = 0
            last_pub = 0.0

            while rclpy.ok() and not res_future.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                elapsed = time.time() - t0
                updated = False
                while idx < n and waypoints[idx]["t"] <= elapsed + 0.05:
                    wp = waypoints[idx]
                    if wp["pen_down"]:
                        drawn_strokes.setdefault(wp["stroke_id"], []).append(wp)
                        updated = True
                    idx += 1
                if updated and (time.time() - last_pub) > 0.08:
                    ma = MarkerArray()
                    for sid, pts in drawn_strokes.items():
                        if len(pts) < 2:
                            continue
                        m = Marker()
                        m.header.frame_id = "world"
                        m.header.stamp = self.get_clock().now().to_msg()
                        m.ns = "live_trail"
                        m.id = live_marker_id + sid
                        m.type = Marker.LINE_STRIP
                        m.action = Marker.ADD
                        m.scale.x = 0.011
                        r, g, b, a = pts[0]["color"]
                        m.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
                        for wp in pts:
                            xyz = wp["xyz"]
                            m.points.append(Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))
                        ma.markers.append(m)
                    self.marker_pub.publish(ma)
                    last_pub = time.time()

            res = res_future.result()
            self.publish_preview_markers(waypoints, clear_first=False)
            if res is not None and res.result.error_code == 0:
                self.get_logger().info(f"'{label}' completed successfully!")
                return True
            self.get_logger().warn(
                f"'{label}' finished with controller error_code="
                f"{res.result.error_code if res else 'None'}"
            )
            return res is not None

        def go_home(self, duration: float = 2.5) -> bool:
            q_home = np.zeros(5)
            wp = [{
                "q": q_home,
                "t": duration,
                "xyz": self.kin.fk_tip(q_home),
                "pen_down": False,
                "label": "home",
                "color": (1.0, 1.0, 1.0, 1.0),
                "stroke_id": 0,
            }]
            return self.execute_waypoints(wp, "home")


def parse_args(default_shape: str = "all"):
    parser = argparse.ArgumentParser(
        description="Draw big circle, square, and letters Y M H with BT5 robotic arm."
    )
    parser.add_argument(
        "--shape",
        choices=["circle", "square", "y", "m", "h", "ymh", "all", "home"],
        default=default_shape,
        help="Shape to draw (default: %(default)s).",
    )
    parser.add_argument(
        "--mode",
        choices=["controller", "moveit"],
        default="controller",
        help="Execution backend: 'controller' (FollowJointTrajectory) or 'moveit' (ExecuteTrajectory).",
    )
    parser.add_argument(
        "--plane",
        choices=["vertical", "horizontal"],
        default="vertical",
        help="Drawing plane orientation (default: vertical board in front of arm).",
    )
    parser.add_argument("--scale", type=float, default=1.0, help="Size multiplier (default: 1.0).")
    parser.add_argument("--speed", type=float, default=1.0, help="Speed multiplier (default: 1.0).")
    parser.add_argument("--loop", action="store_true", help="Repeat continuously.")
    parser.add_argument("--hold", type=float, default=1.5, help="Pause (s) between shapes in 'all' mode.")
    parser.add_argument("--dry-run", action="store_true", help="Validate IK & servo limits without ROS.")
    parser.add_argument("--export-arduino", type=str, default=None, help="Export PROGMEM C header for Arduino Uno.")
    # Ignore ROS2 remapping args (--ros-args ...)
    args, _ = parser.parse_known_args()
    return args


def run_cli(default_shape: str = "all"):
    args = parse_args(default_shape=default_shape)
    kin = BT5Kinematics()

    if args.export_arduino:
        export_arduino_header(args.export_arduino, kin, scale=args.scale)
        return

    if args.dry_run:
        test_list = ["circle", "square", "y", "m", "h", "ymh"] if args.shape == "all" else [args.shape]
        print(f"URDF: {kin.urdf_path}")
        print(f"Board center (world): {np.round(kin.board_center, 4)}, plane={args.plane}")
        for name in test_list:
            if name == "home":
                continue
            items = get_shape_strokes(name, scale=args.scale, plane=args.plane)
            wps, max_err = build_joint_path(kin, items, np.zeros(5), plane=args.plane, speed=args.speed)
            qs = np.array([w["q"] for w in wps])
            degs_min = np.degrees(qs.min(axis=0)) + 90.0
            degs_max = np.degrees(qs.max(axis=0)) + 90.0
            print(
                f"  {name:6s}: {len(wps):3d} pts, dur={wps[-1]['t']:5.1f}s, "
                f"max_err={max_err*1000:5.2f} mm, "
                f"servo_deg=[{np.round(degs_min,1)} .. {np.round(degs_max,1)}]"
            )
        return

    if not HAS_ROS:
        print("ROS 2 Python libraries not found. Source /opt/ros/jazzy/setup.bash first.", file=sys.stderr)
        sys.exit(1)

    rclpy.init()
    node = BT5ShapeDrawer(kin, mode=args.mode)
    try:
        if not node.wait_for_ready():
            sys.exit(1)

        sequence = ["circle", "square", "ymh"] if args.shape == "all" else [args.shape]
        while rclpy.ok():
            for name in sequence:
                if not rclpy.ok():
                    break
                if name == "home":
                    node.go_home()
                    continue
                node.clear_markers()
                node.publish_board_marker(plane=args.plane)
                items = get_shape_strokes(name, scale=args.scale, plane=args.plane)
                wps, max_err = build_joint_path(
                    kin, items, node.current_q, plane=args.plane, speed=args.speed
                )
                node.get_logger().info(
                    f"Planned '{name}': {len(wps)} waypoints, max IK error = {max_err*1000:.2f} mm"
                )
                node.execute_waypoints(wps, name)
                if args.hold > 0 and (len(sequence) > 1 or args.loop):
                    time.sleep(args.hold)
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_cli("all")
