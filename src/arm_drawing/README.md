# arm_drawing — MoveIt mock letter simulation

This package provides normalized 2-D letter strokes, a JSON dry-run preview,
and a sequential-IK simulation that animates the BT5 arm in RViz.

## Supported letters

The simulator draws one capital letter per run: Y, M, J, S, or H. The default
letter is 10 mm x 10 mm, centered on the current gripper position in base_link.

## Install dependencies (ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-trac-ik-kinematics-plugin \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-mock-components \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  python3-colcon-common-extensions \
  python3-rosdep
```

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

One command starts MoveIt, RViz, mock ros2_control, and the drawing node:

```bash
ros2 launch arm_drawing draw_letter_sim.launch.py letter:=LETTER_Y
```

Use letter:=LETTER_M, letter:=LETTER_J, letter:=LETTER_S, or letter:=LETTER_H for other supported letters. The LETTER_ prefix prevents ROS launch YAML from interpreting Y as a boolean.

The node samples each stroke in Cartesian space, solves each sample using
position-only TRAC-IK seeded from the previous solution, checks joint-step
continuity, creates one complete joint trajectory, and sends it through
MoveIt's /execute_trajectory action. RViz animates the arm using mock hardware.
No partial trajectory is executed if planning fails.

## Parameters

| Parameter | Default | Meaning |
|---|---:|---|
| letter_width_mm | 10.0 | Letter width |
| letter_height_mm | 10.0 | Letter height |
| pen_lift_mm | 1.0 | Lift between pen-down strokes |
| cartesian_step_mm | 0.5 | Maximum distance between IK samples |
| ik_timeout_sec | 0.5 | Initial IK timeout per sample |
| max_joint_step_rad | 0.45 | Abort threshold for one joint step |
| max_joint_speed_rad_s | 0.35 | Conservative trajectory timing |

## Dry-run preview

```bash
ros2 run arm_drawing draw_text_preview YMSH
```

## Hardware safety

**Simulation only.** Before execution, the node verifies that
robot_state_publisher's robot_description contains
mock_components/GenericSystem. If it cannot confirm mock hardware, it refuses
to send the trajectory. The serial bridge and physical servo/PCA9685 path are
not used or validated by this feature. Do not replace the mock plugin with real
hardware and assume this drawing node is safe for a physical arm.
