# BT5 Robotic Arm

ROS 2 Jazzy project for visualizing a robotic arm from its URDF and testing motion planning with MoveIt 2.

## Project packages

| Package | Purpose |
|---|---|
| `bt5_urdf` | Robot URDF, STL meshes, RViz configuration, and URDF visualization launch file |
| `bt5_urdf_moveit_config` | MoveIt 2 configuration, planning groups, controller configuration, and demo launch files |
| `arm_serial` | Experimental ROS 2-to-serial bridge for a future Arduino connection (not validated for hardware motion) |\n| `arm_drawing` | Dry-run 2-D stroke generator and preview for Y, M, J, S, H |

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- MoveIt 2 for the planning demo
- RViz 2, Xacro, Robot State Publisher, and Joint State Publisher GUI

Install the main ROS packages:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-rviz2 \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-xacro \
  python3-serial
```

## Get the source code

Create a workspace and clone this repository into its `src` directory:

```bash
mkdir -p ~/bt5_ws/src
cd ~/bt5_ws/src
git clone https://github.com/bti5aa/BT5-Robotic-Arm.git
```

Build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/bt5_ws
colcon build --symlink-install
source install/setup.bash
```

Source the workspace in every new terminal before running its packages:

```bash
source /opt/ros/jazzy/setup.bash
source ~/bt5_ws/install/setup.bash
```

## Run the URDF visualization

```bash
ros2 launch bt5_urdf urdf.launch.xml
```

This launch file starts Robot State Publisher, Joint State Publisher GUI, and RViz 2. Use the joint sliders to inspect the robot model.

## Run the MoveIt 2 demo

```bash
ros2 launch bt5_urdf_moveit_config demo.launch.py
```

The demo launch starts the MoveIt planning environment and RViz Motion Planning interface. Select the configured planning group, set a target, and use **Plan** followed by **Execute** to test the simulated trajectory.

## Letter drawing (dry-run stage)\n\nThe new `arm_drawing` package generates normalized 2-D pen strokes for the requested capital letters Y, M, J, S, and H. It currently previews paths only; it does not send robot commands.\n\n```bash\nsource /opt/ros/jazzy/setup.bash\ncd ~/bt5_ws\ncolcon build --symlink-install --packages-select arm_drawing\nsource install/setup.bash\nros2 run arm_drawing draw_text_preview YMJSH\n```\n\nThe generated millimetre coordinates are local drawing-plane coordinates, not robot-frame poses. Hardware execution must wait until the pen-tip frame, paper plane, workspace, joint limits, and servo calibration are measured and validated.\n\n## Hardware integration status

The `arm_serial` package is an experimental starting point for serial communication. It currently subscribes to `/joint_states`, assumes a fixed serial device path (`/dev/ttyACM0`), and sends up to five joint-angle values. It is **not yet a verified hardware-control interface** and does not currently implement a complete six-servo (five arm joints plus gripper) control path.

Before connecting real servos:
- Verify the joint-to-servo mapping, direction, offsets, and safe angle limits.
- Use a suitable regulated external servo power supply; do not power multiple MG90S servos from the Arduino 5 V pin.
- Connect the Arduino, PCA9685, and servo-supply grounds together.
- Test one servo at a time with the arm mechanically supported.
- Replace the prototype `/joint_states` bridge with a validated command/controller interface before using MoveIt execution on hardware.

## Current scope

The repository contains the ROS 2 robot description, STL meshes, RViz visualization configuration, and MoveIt 2 demo configuration. Hardware integration is a work in progress.

## Repository

https://github.com/bti5aa/BT5-Robotic-Arm
