# Arduino Uno + PCA9685 Setup (BT5 Robotic Arm)

This folder contains **two complete Arduino Uno + PCA9685 sketches**:

| Sketch | Purpose |
|---|---|
| `bt5_pca9685_ros2/bt5_pca9685_ros2.ino` | **Live ROS 2 bridge** — receives joint angles from `arm_serial` (MoveIt / RViz / Gazebo / shape scripts) over USB serial at `115200` baud |
| `bt5_pca9685_standalone_shapes/bt5_pca9685_standalone_shapes.ino` | **Standalone shapes** — NO PC or ROS 2 needed! Draws big **Circle**, **Square**, **Y**, **M**, **H**, and **Y M H** directly from exact IK-verified `PROGMEM` tables (`bt5_waypoints.h`) |

## 1. Wiring Diagram

```
Arduino Uno              PCA9685 Board
-----------              -------------
5V          ---------->  VCC   (logic power only!)
GND         ---------->  GND
A4 (SDA)    ---------->  SDA
A5 (SCL)    ---------->  SCL

External Regulated 5V–6V (3A–5A) Power Supply
---------------------------------------------
+5V / +6V   ---------->  V+  (PCA9685 green screw terminal)
GND         ---------->  GND (PCA9685 green screw terminal)
```

> **CRITICAL:** Always connect the Arduino GND, PCA9685 GND, and external servo power supply GND together. **Never** power multiple MG90S/SG90/MG996R servos from the Arduino Uno 5 V pin.

## 2. Servo Channel Mapping

| PCA9685 Channel | URDF Joint | Function |
|---|---|---|
| `CH 0` | `joint1` | Base yaw |
| `CH 1` | `joint2` | Shoulder pitch |
| `CH 2` | `joint3` | Elbow pitch |
| `CH 3` | `joint4` | Wrist roll |
| `CH 4` | `joint5` | Wrist pitch |
| `CH 5` | (optional) | Gripper / pen holder |

## 3. Install Arduino Library

In Arduino IDE:
1. Open **Sketch → Include Library → Manage Libraries...**
2. Search for **`Adafruit PWM Servo Driver Library`**
3. Click **Install** (allow dependencies like `Adafruit BusIO` to install too).
4. Select **Board: Arduino Uno** and your COM/ttyACM port.

## 4. Calibration Before Full Motion

1. Upload `bt5_pca9685_standalone_shapes.ino` with the arm mechanically supported.
2. Open Serial Monitor at **`115200` baud**, line ending **Newline**.
3. Send `0` to move every servo to `90°` (neutral center).
4. Test each joint individually: `J0=90`, `J1=110`, `J2=70`, etc.
5. If a servo moves **backwards** compared to RViz, flip its entry in `SERVO_DIR[]` from `1` to `-1`.
6. If a servo's neutral pose is off by a few degrees, adjust `SERVO_OFFSET_DEG[]`.
7. Copy the same `SERVO_DIR[]` and `SERVO_OFFSET_DEG[]` values to `bt5_pca9685_ros2.ino` (or set ROS 2 params on `serial_bridge`).

## 5. Standalone Serial Monitor Commands (`bt5_pca9685_standalone_shapes.ino`)

| Command | Action |
|---|---|
| `C` | Draw BIG Circle (18 cm diameter) |
| `S` | Draw BIG Square (18 × 18 cm) |
| `Y` | Write BIG Letter Y (18 cm tall) |
| `M` | Write BIG Letter M (18 cm tall) |
| `H` | Write BIG Letter H (18 cm tall) |
| `W` | Write BIG `Y M H` side-by-side (34 × 18 cm) |
| `A` | Demo all shapes in sequence |
| `0` | Return to Home (`90°` on all joints) |
| `J0=90` | Move single servo (`J0`..`J4`) to angle |
| `G=75` | Move gripper servo (`CH 5`) to angle |

## 6. Regenerating Arduino Waypoints

If you change shape sizes or edit the URDF, regenerate `bt5_waypoints.h`:

```bash
python3 src/bt5_urdf/scripts/draw_shapes.py \
  --export-arduino arduino/bt5_pca9685_standalone_shapes/bt5_waypoints.h
```
