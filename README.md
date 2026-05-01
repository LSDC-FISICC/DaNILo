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

The optical encoders are mounted directly on the motor output shaft, **before** this secondary gear stage. As a result, encoder readings reflect motor-shaft speed, not wheel speed. To obtain the actual wheel angular velocity the encoder value must be divided by 2.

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
| `CPR` | 400 | Counts per revolution (quadrature ×4) |
| `PID_R_KP` / `PID_L_KP` | 0.125 | Proportional gain (right / left) |
| `PID_R_KI` / `PID_L_KI` | 0.001 | Integral gain (right / left) |
| Max velocity | ±3.0 rad/s | Per-wheel command limit |
| PWM frequency | 1 kHz | Motor driver switching frequency |

### Serial Protocol

Commands are sent from the ROS host to the STM32 and responses are read back.

**Command (host → MCU)**
```
RM/<vel_right>/<vel_left>/\r
```
Example: `RM/1.57/-1.57/\r` (spin in place at ~0.5 π rad/s each wheel)

**Response (MCU → host)**
```
VEL,<omega_right>,<omega_left>
```
Example: `VEL,1.54,-1.55`

Velocities are in **rad/s**. The MCU clamps commands to ±3.0 rad/s before applying them to the PID controllers.

---

## ROS Package — `ros_dani/`

A standard **catkin** package (ROS 1). Dependencies: `roscpp`, `rospy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `tf`, and `Eigen3`.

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
