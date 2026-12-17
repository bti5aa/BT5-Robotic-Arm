# arm_drawing — Y / M / J / S / H

This package adds a first, deliberately safe stage of the drawing feature:
hand-authored 2-D stroke paths for the five requested capital letters.

## Current behavior

- Accepts sequences made only from Y, M, J, S and H (case-insensitive).
- Generates separate pen-down strokes in millimetres in a local 2-D drawing
  plane.
- A transition between stroke lists means the arm must lift the fixed pen,
  reposition, and lower it again.
- Includes a command-line dry-run preview.

## Build and preview

From the repository workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/bt5_ws
colcon build --symlink-install --packages-select arm_drawing
source install/setup.bash
ros2 run arm_drawing draw_text_preview YMJSH
```

You can change the nominal letter size:

```bash
ros2 run arm_drawing draw_text_preview YMSH --width 18 --height 25 --spacing 7
```

## Safety and integration status

**This package does not move the robot.** The generated millimetre coordinates
are local drawing-plane coordinates, not world-frame XYZ targets or servo
angles. Do not connect these paths directly to the existing serial bridge.

Before enabling physical motion, the project must:
1. Establish the actual tool-tip frame and pen orientation from the assembled arm.
2. Measure and configure the paper plane and safe lift height.
3. Calibrate the reachable drawing area and validate every point in simulation.
4. Verify the actual servo mapping, direction, offsets, limits and power supply.
5. Replace the prototype `/joint_states` serial bridge with a validated
   command/controller interface. `/joint_states` is state feedback and must
   not be used as a motion-command topic.
6. Test with low speed, the arm supported, and an accessible emergency stop.

The current MoveIt configuration uses mock ros2_control hardware. The physical
drawing execution stage is not implemented yet.
