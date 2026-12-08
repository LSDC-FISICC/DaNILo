# DaNILo — Differential Drive Robot Platform

![DaNILo robot](DaNILo.jpeg)

DaNILo is a four-wheeled skid-steering robot platform designed for research and education. It uses two geared DC motors with quadrature optical encoders, an STM32F4 Discovery board running closed-loop PID speed controllers, a ROS 1 software stack for high-level control and navigation, and a [YDLidar TG50](https://www.ydlidar.com/product/ydlidar-tg50) for [GMapping](https://wiki.ros.org/gmapping) SLAM.

---

## Repository Structure

```
DaNILo/
├── DaNI-ST-Drivers/     # STM32 firmware (Keil MDK project)
├── ros_dani/            # ROS 1 catkin package
└── PCBs/                # Altium Designer PCB projects
    ├── Shield-Discovery-DaNI/          # STM32 Discovery motor-driver shield
    └── Breakout_Board_ToF_Sensor/      # ToF sensor breakout board
```

---

## Hardware Overview

| Component | Details |
|-----------|---------|
| Microcontroller | [STM32F4 Discovery](https://www.st.com/en/evaluation-tools/32f429idiscovery.html) (STM32F429ZITx, ARM Cortex-M4) |
| Drive motors | 2× geared DC motors with quadrature optical encoders |
| Drivetrain | Skid-steering (4 wheels, 2 independent motor channels) |
| Encoder resolution | 100 PPR / 400 CPR (quadrature) |
| Lidar | [YDLidar TG50](https://www.ydlidar.com/product/ydlidar-tg50) |
| Depth camera (optional) | [Intel RealSense D435i](https://www.realsenseai.com/products/depth-camera-d435i/) |
| Host computer | Any Linux PC running ROS 1 (Noetic) |
| Host ↔ MCU link | USB–UART at 115 200 baud (`/dev/ttyUSB0`) |

### Drivetrain & Encoder Mechanics

Each motor includes an internal gearbox. The output shaft of that gearbox is connected to a secondary stage that drives both wheels on the same side, with a gear ratio of **2:1** (two turns of the motor output shaft per one turn of the wheel-side gearbox output).

The optical encoders are mounted directly on the motor output shaft, **before** this secondary gear stage. As a result, encoder readings reflect motor-shaft speed, not wheel speed. To obtain the actual wheel angular velocity the encoder value must be divided by 2. The firmware does this (`GEAR` and `RAD_PER_COUNT` in `DANI.h`), so `VEL` and `ENC` are in wheel units.

### STM32 Pin Assignment

| Signal | Pin(s) | Timer |
|--------|--------|-------|
| Encoder 0 (A/B) | PA8, PA9 | TIM1 |
| Encoder 1 (A/B) | PC6, PC7 | TIM8 |
| PWM Motor 0 | PA7 | TIM3 CH2 |
| PWM Motor 1 | PA6 | TIM3 CH1 |
| Direction Motor 0 | PA3 | GPIO |
| Direction Motor 1 | PA0 | GPIO |
| USART3 TX | PB10 | — |
| USART3 RX | PB11 | — |

---

## Firmware — `DaNI-ST-Drivers/`

Built with **Keil MDK** (`PITSCO.uvprojx`). The firmware runs a 500 Hz SysTick control loop.

### Key parameters (`DANI.h`)

| Parameter | Value | Description |
|-----------|-------|-------------|
| `FREQ` | 500 Hz | Control loop frequency |
| `PPR` | 100 | Pulses per revolution |
| `CPR` | 400 | Counts per motor-shaft revolution (quadrature ×4) |
| `GEAR` | 2 | Motor shaft to wheel (secondary stage) |
| `RAD_PER_COUNT` | 2π / (CPR · GEAR) | Wheel angle per encoder count |
| `PID_R_KP` / `PID_L_KP` | 0.0625 | Proportional gain (right / left) |
| `PID_R_KI` / `PID_L_KI` | 0.0005 | Integral gain (right / left) |
| `VEL_LIMIT` | ±6.0 rad/s | Per-wheel command limit |
| `STREAM_DIV` | 10 | Telemetry every 10 control ticks (50 Hz) |

**Changes of 2026-12-04 (not yet tested on the robot):**

- Both moving-average buffers used to share one index that advanced twice per tick, so each buffer filled only 8 of its 16 slots and the measured speed was **half** the wheel speed. The PID closed the loop on that value, so the wheels turned at about twice the command, and the old ±3.0 rad/s limit acted as about ±6 rad/s. The buffers now share one index that advances once per tick. The PID gains were halved and the limit raised to ±6.0 rad/s to keep the same closed-loop behaviour and top speed; the PID tuning must be checked on the robot.
- The angle used to be computed from the absolute 16-bit counter cast to `int16_t`, which jumps by 65536 counts every time the counter crosses 32767 (about every 82 wheel turns) and kicks the PID. The firmware now integrates the count difference of each tick, which is correct across wrap-around, into 32-bit accumulated counts.
- The angle scale used `CPR - 1`; it now uses `CPR · GEAR`.
- Optional 50 Hz telemetry with accumulated counts, MCU time and PWM duty (see `STREAM` below), for logging data for kinematic identification.
- Incoming commands are now null-terminated and bounded to the receive buffer.

Bench check after flashing: command `RM/1/1/` for 10 s. The wheels should turn about 1.6 times (10 rad), and `ENC` counts should grow by about 1270 (10 / `RAD_PER_COUNT`).
| PWM frequency | 1 kHz | Motor driver switching frequency |

### Serial Protocol

Commands are sent from the ROS host to the STM32 and responses are read back.

**Command (host → MCU)**
```
RM/<vel_right>/<vel_left>/\r
STREAM/<1|0>/\r
```
`STREAM/1/` starts the 50 Hz telemetry and `STREAM/0/` stops it (off at power-up, so the `VEL` polling of the ROS 1 node keeps working).
Example: `RM/1.57/-1.57/\r` (spin in place at ~0.5 π rad/s each wheel)

**Response (MCU → host)**
```
VEL,<omega_right>,<omega_left>
```
Example: `VEL,1.54,-1.55`

Velocities are in **rad/s** of the wheel. The MCU clamps commands to ±6.0 rad/s before applying them to the PID controllers.

**Telemetry (MCU → host, while streaming)**
```
ENC,<t_ms>,<counts_right>,<counts_left>,<pwm_right>,<pwm_left>
```
Example: `ENC,120340,15873,15790,0.412,0.405`

`t_ms` is the MCU time in milliseconds, the counts are accumulated wheel encoder counts (32-bit, `RAD_PER_COUNT` rad each, same sign as `VEL`), and the PWM duty is the signed motor command in [−1, 1]. The host gets the wheel angle of any time window as a difference of counts, without the 16 ms averaging of `VEL`.

---

## ROS Package — `ros_dani/`

A standard **catkin** package (ROS 1). Dependencies: `roscpp`, `rospy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf`, `Eigen3` and `pyserial`.

### Nodes

#### `serial` — `scripts/teleop.py`

Bridges ROS velocity commands to the STM32 over serial.

| Direction | Topic | Type | Description |
|-----------|-------|------|-------------|
| Subscribe | `/cmd_vel` | `geometry_msgs/Twist` | Cartesian velocity commands |
| Publish | `/wheel_velocities` | `geometry_msgs/Twist` | Wheel angular velocity feedback |

Converts `(v_x, ω)` to per-wheel angular velocities using differential-drive kinematics:

```
ω_R = v_x / r + ω · b / r
ω_L = v_x / r − ω · b / r
```

Where `r = 0.05 m` (wheel radius) and `b = 0.19 m` (wheel separation).

#### `dani_serial` — `scripts/dani_serial.py` (data sessions, firmware a828157 or later)

Replaces `teleop.py` (only one node may own the serial port). It forwards `/cmd_vel` as `RM/<ω_R>/<ω_L>/` (clamped to ±6 rad/s), sends `STREAM/1/` on start and `RM/0/0/`, `STREAM/0/` on exit, and publishes every 50 Hz `ENC` line:

| Topic | Type | Content |
|-------|------|---------|
| `/dani/enc` | `std_msgs/Float64MultiArray` | `[t_ms, counts_R, counts_L, pwm_R, pwm_L]` exactly as sent by the MCU |
| `/dani/joint_states` | `sensor_msgs/JointState` | names `[left, right]`; wheel angle [rad], speed from counts / MCU time [rad/s]; `effort` = PWM duty in [−1, 1], **not a torque** (no current sensor) |
| `/dani/cmd_wheels` | `std_msgs/Float64MultiArray` | `[ω_R, ω_L]` setpoints actually sent [rad/s] |
| `/wheel_velocities` | `geometry_msgs/Twist` | v and ω from the encoder counts, for `odometry_publisher` |

Parameters: `~port` (`/dev/ttyUSB0`), `~baud` (115200), `~wheel_radius` (0.05), `~half_track` (0.19, same meaning as in `DaNI_odom.cpp`), `~cmd_timeout` (0 = off; seconds without `/cmd_vel` before a stop). Works with Python 2 and 3.

```bash
roslaunch ros_dani dani_record.launch record:=true run:=recta_f_15   # bag in ~/bags/recta_f_15_<date>.bag
```

`dani_record.launch` starts `dani_serial`, `odometry` and the keyboard teleop, and with `record:=true` records `/dani/*`, `/cmd_vel`, `/wheel_velocities`, `/odom`, `/scan` and TF. Start the LiDAR driver separately.

#### `odometry` — `src/DaNI_odom.cpp`

Integrates wheel velocities into a full odometry estimate.

| Direction | Topic / Frame | Type | Description |
|-----------|---------------|------|-------------|
| Subscribe | `/wheel_velocities` | `geometry_msgs/Twist` | Per-wheel angular velocity |
| Publish | `/odom` | `nav_msgs/Odometry` | Pose + velocity with covariance |
| Broadcast | `odom → base_link` | TF | Transform for navigation stack |

Covariance grows proportionally to wheel motion using a slip model (`k = 0.01`). Eigen3 handles the covariance matrix propagation.

#### `teleop_dani` (external)

Standard [`teleop_twist_keyboard`](https://wiki.ros.org/teleop_twist_keyboard) node launched from `launch_dani.launch`. Publishes keyboard-driven commands to `/cmd_vel`.

### Launch

```bash
roslaunch ros_dani launch_dani.launch
```

This starts all three nodes: `serial`, `teleop_dani`, and `odometry`.

### Topic Graph

```
[Keyboard]
    │  teleop_twist_keyboard
    ▼
/cmd_vel  (geometry_msgs/Twist)
    │  teleop.py (serial node)
    ▼
[STM32 via USART — /dev/ttyUSB0]
    │  PID @ 500 Hz
    ▼
/wheel_velocities  (geometry_msgs/Twist)
    │  DaNI_odom.cpp
    ▼
/odom  (nav_msgs/Odometry)  +  TF: odom → base_link
```

---

## SLAM — YDLidar TG50

The robot mounts a **[YDLidar TG50](https://www.ydlidar.com/products/view/26.html)** for 2-D laser scanning. Use the [`ydlidar_ros`](https://github.com/ydlidar/ydlidar_ros_driver) driver and configure it to publish on `/scan`, then run **[GMapping](https://wiki.ros.org/gmapping)**:

```bash
rosrun gmapping slam_gmapping scan:=/scan
```

Ensure the `base_link → laser` static transform is published to match the physical lidar mounting position.

---

## Optional — Intel RealSense D435i

An [Intel RealSense D435i](https://www.realsenseai.com/products/depth-camera-d435i/) depth camera can be mounted on the robot for RGB-D perception or visual odometry.

### Installation

1. Install the [Intel RealSense SDK 2.0 (librealsense)](https://github.com/IntelRealSense/librealsense/blob/master/doc/installation.md) on the host PC.
2. Install the [realsense-ros](https://github.com/IntelRealSense/realsense-ros) ROS wrapper into your catkin workspace:

```bash
cd ~/catkin_ws/src
git clone https://github.com/IntelRealSense/realsense-ros.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Launch

```bash
roslaunch realsense2_camera rs_camera.launch
```

This publishes color, depth, and aligned point-cloud topics under `/camera/`. Publish a `base_link → camera_link` static transform to match the physical mounting position.

---

## Building

### Firmware

1. Open `DaNI-ST-Drivers/PITSCO.uvprojx` in Keil MDK.
2. Build and flash to the STM32F4 Discovery board.

### ROS Package

```bash
cd ~/catkin_ws/src
ln -s /path/to/DaNILo/ros_dani .
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## Dependencies

| Layer | Dependency |
|-------|-----------|
| Firmware | Keil MDK, CMSIS-DSP, ARM CMSIS-RTOS |
| ROS | ROS 1 (Noetic/Melodic), [`teleop_twist_keyboard`](https://wiki.ros.org/teleop_twist_keyboard), [`ydlidar_ros`](https://github.com/ydlidar/ydlidar_ros_driver), [`gmapping`](https://wiki.ros.org/gmapping) |
| ROS (optional) | [`realsense-ros`](https://github.com/IntelRealSense/realsense-ros) |
| Host (optional) | [Intel RealSense SDK 2.0](https://github.com/IntelRealSense/librealsense) |
| Build (ROS) | Eigen3 (`libeigen3-dev`) |

---

## License

See individual component subdirectories for their respective licenses. The PID library (`DaNI-ST-Drivers/PID-Library-main/`) is distributed under its own open-source license.
