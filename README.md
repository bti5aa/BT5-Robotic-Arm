# BT5 Robotic Arm

ROS 2 Jazzy project for the BT5 5-DOF robotic arm with **RViz 2**, **MoveIt 2**, **Gazebo Harmonic**, **big Cartesian shape drawing** (Circle, Square, **Y**, **M**, **H**), and **Arduino Uno + PCA9685** real-hardware control.

## What's included

| Path | Purpose |
|---|---|
| `src/bt5_urdf` | Fixed URDF (grounded on `Z=0`, `tool_tip` link, `±90°` servo-matched limits), STL meshes, Gazebo Harmonic world, RViz config, and Cartesian drawing nodes (`draw_shapes.py`, `circle_trajectory.py`, `square_trajectory.py`, `ymh_trajectory.py`) |
| `src/bt5_urdf_moveit_config` | MoveIt 2 config (`KDL` + `position_only_ik: true` for 5-DOF arm), `ros2_control` (mock & Gazebo Harmonic), launch files for MoveIt, Gazebo, Gazebo+MoveIt, and live Arduino |
| `src/arm_serial` | Fixed ROS 2-to-serial bridge (matches `msg.name`, rate-limited, deadband, offsets/directions, auto-reconnect, optional gripper CH 5) |
| `arduino/` | Two ready-to-upload Arduino Uno + PCA9685 sketches: live ROS 2 bridge + standalone shape player with exact IK-verified `PROGMEM` waypoints |
| `solidworks/` | SolidWorks CAD parts and assemblies (`.SLDPRT`, `.SLDASM`) |

## Requirements (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-rviz2 \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-xacro \
  python3-numpy \
  python3-serial
```

## Build

Copy/clone into a ROS 2 workspace (so `src/` contains `bt5_urdf`, `bt5_urdf_moveit_config`, `arm_serial`), then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 1. URDF Visualization (RViz 2)

```bash
ros2 launch bt5_urdf urdf.launch.xml
```

## 2. MoveIt 2 + RViz 2 Demo

Terminal 1:
```bash
ros2 launch bt5_urdf_moveit_config demo.launch.py
```

Terminal 2 — draw big shapes with live glowing RViz trail (`/drawing_markers`):
```bash
# Draw ALL big shapes in sequence: Circle -> Square -> Y M H
ros2 run bt5_urdf draw_shapes.py --shape all

# Or individual BIG shapes:
ros2 run bt5_urdf circle_trajectory.py                     # 18 cm diameter circle
ros2 run bt5_urdf square_trajectory.py                     # 18 x 18 cm square
ros2 run bt5_urdf ymh_trajectory.py                        # BIG "Y M H" (34 x 18 cm)
ros2 run bt5_urdf draw_shapes.py --shape y                 # Single giant Y (18 cm tall)
ros2 run bt5_urdf draw_shapes.py --shape m                 # Single giant M (18 cm tall)
ros2 run bt5_urdf draw_shapes.py --shape h                 # Single giant H (18 cm tall)
ros2 run bt5_urdf draw_shapes.py --shape home              # Return to home

# Optional flags:
#   --mode moveit         (execute through MoveIt's /execute_trajectory action)
#   --plane horizontal    (draw flat on a tabletop plane instead of vertical board)
#   --scale 1.0 --speed 1.0 --loop
#   --dry-run             (check IK error and servo degree ranges without ROS)
```

## 3. Gazebo Harmonic + MoveIt 2 + RViz 2

Terminal 1 (Gazebo only):
```bash
ros2 launch bt5_urdf_moveit_config gazebo.launch.py
```

OR Terminal 1 (Full stack: Gazebo Harmonic + MoveIt 2 + RViz 2):
```bash
ros2 launch bt5_urdf_moveit_config gazebo_moveit.launch.py
```

Terminal 2 (same drawing commands work in Gazebo too!):
```bash
ros2 run bt5_urdf draw_shapes.py --shape all
```

## 4. Real Hardware: Arduino Uno + PCA9685

See [`arduino/README_ARDUINO.md`](arduino/README_ARDUINO.md) for wiring, power safety, and calibration.

### Option A — Live control from ROS 2 / MoveIt / Gazebo
1. Upload `arduino/bt5_pca9685_ros2/bt5_pca9685_ros2.ino` to Arduino Uno.
2. Launch MoveIt + serial bridge together:
```bash
ros2 launch bt5_urdf_moveit_config demo_with_arduino.launch.py port:=/dev/ttyACM0 baud:=115200
```
3. Run any shape script in another terminal (the real arm moves live with RViz!).

### Option B — Standalone (no PC or ROS 2 needed)
1. Upload `arduino/bt5_pca9685_standalone_shapes/bt5_pca9685_standalone_shapes.ino` to Arduino Uno.
2. Open Serial Monitor (`115200` baud, Newline) and send: `C` (Circle), `S` (Square), `Y`, `M`, `H`, `W` (`Y M H`), `A` (All), or `0` (Home).
