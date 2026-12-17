# BT5 Robotic Arm

ROS 2 Jazzy robotic-arm project containing the URDF model, MoveIt 2 planning
configuration, RViz visualization, letter paths, and a mock-hardware drawing
demonstration.

## Packages

| Package | Purpose |
|---|---|
| bt5_urdf | Robot URDF, STL meshes, RViz configuration and URDF visualization |
| bt5_urdf_moveit_config | MoveIt 2, TRAC-IK and mock ros2_control configuration |
| arm_drawing | Letter paths, dry-run preview and sequential-IK mock simulation |
| arm_serial | Experimental serial bridge; not validated for physical motion |

## Requirements and dependencies

Ubuntu 24.04 and ROS 2 Jazzy are required.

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
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  python3-colcon-common-extensions \
  python3-rosdep
```

## Clone and build

```bash
git clone -b feature/letter-drawing-fixed https://github.com/bti5aa/BT5-Robotic-Arm.git ~/BT5-Robotic-Arm
cd ~/BT5-Robotic-Arm
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

For an existing clone, update the drawing branch and rebuild:

```bash
cd ~/BT5-Robotic-Arm
git switch feature/letter-drawing-fixed
git pull origin feature/letter-drawing-fixed
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Draw a letter in RViz

The launch file starts the MoveIt demo, RViz, mock ros2_control, and the
drawing node:

```bash
ros2 launch arm_drawing draw_letter_sim.launch.py letter:=LETTER_Y
```

Supported letters: Y, M, J, S, and H. Example:

```bash
ros2 launch arm_drawing draw_letter_sim.launch.py letter:=LETTER_M
```

The default demonstration draws a 10 mm x 10 mm letter with a 1 mm pen lift.
The node uses sequential position-only TRAC-IK, checks joint continuity,
builds the complete trajectory before execution, and animates it through
MoveIt's /execute_trajectory action on mock hardware. If any IK sample fails,
a joint step is too large, or mock hardware cannot be verified, no partial
trajectory is executed.

The dry-run text preview remains available:

```bash
ros2 run arm_drawing draw_text_preview YMSH
```

## Hardware status

The drawing launch uses mock_components/GenericSystem and verifies that mock
plugin before execution. This is not a physical robot controller. The
experimental arm_serial bridge is not a validated motion-control path.
Physical servo use requires a separately reviewed controller, measured tool
and paper frames, calibrated servo directions/offsets/limits, validated
collision/workspace limits, suitable external servo power, and an accessible
emergency stop. Do not use this drawing feature on real hardware as-is.

Repository: https://github.com/bti5aa/BT5-Robotic-Arm
