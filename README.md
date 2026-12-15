# DaNILo — Differential Drive Robot Platform

![DaNILo robot](DaNILo.jpeg)

DaNILo is a four-wheeled skid-steering robot platform designed for research and education. It uses two geared DC motors with quadrature optical encoders, an STM32F4 Discovery board running closed-loop PID speed controllers, a **ROS 2 Foxy** software stack for high-level control, odometry and data logging, and a [YDLidar TG50](https://www.ydlidar.com/product/ydlidar-tg50) 2D LiDAR with [KISS-ICP](https://github.com/PRBonn/kiss-icp) LiDAR odometry.

> **Branches:** `ros2` (this branch) runs on ROS 2 Foxy (Ubuntu 20.04, the newest Ubuntu the robot's Jetson supports). `main` keeps the ROS 1 (Noetic/Melodic) catkin package. The firmware is the same on both.

---

## Repository Structure

```
DaNILo/
├── DaNI-ST-Drivers/     # STM32 firmware (Keil MDK project)
├── ros_dani/            # ROS 2 package: serial bridge, wheel odometry, bag recorder, launch files
├── dani_kiss_icp/       # ROS 2 package: KISS-ICP odometry from the 2D LaserScan (Foxy)
├── docker/              # optional Dockerfile for ROS 2 Foxy on PCs without Ubuntu 20.04
├── dani.repos           # third-party sources (YDLidar driver and SDK) for vcstool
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
| Host computer | NVIDIA Jetson (Ubuntu 20.04) or any Linux PC running ROS 2 Foxy |
| Host ↔ MCU link | USB–UART at 115 200 baud (`/dev/ttyUSB0`) |
| Current sensing | None (Cytron H-bridge): the PWM duty is logged instead |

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
`STREAM/1/` starts the 50 Hz telemetry and `STREAM/0/` stops it (off at power-up, so hosts that only poll `VEL/` keep working).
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

## ROS 2 Software (Foxy)

Two colcon packages plus two third-party ones:

| Package | Contents |
|---------|----------|
| `ros_dani` | `dani_serial.py` (serial bridge), `odometry_publisher` (wheel odometry), `bag_recorder.py` + `record.py` (rosbag2 recording), launch files and parameters |
| `dani_kiss_icp` | `kiss_icp_2d_node`: KISS-ICP LiDAR odometry from `/scan` → `/kiss/odometry` |
| `ydlidar_ros2_driver` (external, `master` branch) | YDLidar TG50 driver → `/scan` |
| `teleop_twist_keyboard` (apt) | keyboard driving → `/cmd_vel` |

### Architecture

```
 teleop_twist_keyboard ──/cmd_vel──┐
   (or ros2 topic pub, a planner)  │
                                   ▼
                     ┌──────────────────────────┐  RM/<w_R>/<w_L>/ , STREAM/1/   ┌──────────────────┐
                     │  serial  (dani_serial.py)│ ─────────────────────────────▶ │ STM32F4 Discovery│
                     │  only owner of ttyUSB0   │ ◀───────────────────────────── │ PID @ 500 Hz     │
                     └──────────────────────────┘  ENC,t_ms,cR,cL,pwmR,pwmL 50 Hz└──────────────────┘
        /dani/enc  /dani/joint_states  /dani/pwm  /dani/cmd_wheels  /wheel_velocities
                                                                         │
                                         odometry (odometry_publisher) ◀─┘ → /odom + TF odom→base_link

 YDLidar TG50 ── ydlidar_ros2_driver ── /scan ── kiss_icp_node (dani_kiss_icp) → /kiss/odometry
                                                   (uses TF base_link→laser_frame)

 bag_recorder ── ros2 bag record -s mcap ──▶ ~/bags/<day><month>_<place>_<run>_<n>/
```

**How data is requested from the Discovery.** The board is not polled. When `dani_serial.py` starts it sends `STREAM/1/`, and from then on the firmware pushes one `ENC` line every 10 ticks of its 500 Hz loop (50 Hz). A reader thread splits the lines and publishes them, stamped with the ROS time of arrival; wheel speeds are computed from the MCU `t_ms`, so they do not carry the USB jitter. Each `/cmd_vel` becomes one `RM/…/` command. With firmware older than a828157 (no `ENC`), the node falls back to polling `VEL/` at 10 Hz. On exit it sends `RM/0/0/` and `STREAM/0/`.

**Current.** The DaNI driver has no current sensor. `/dani/pwm` (the signed duty cycle d of each side) replaces the `/motor_amps` topic of the ENEL mini rover. The motor current is estimated offline with the DC-motor model i ≈ (d · V_bat − k_e · ω_motor) / R, using V_bat measured by hand at the start and end of each run and k_e, R from the wheels-in-the-air bench test (ENEL-SINDy `docs/PROTOCOLO_DANI.md`, sections 1 and 3).

### Nodes

#### `serial` — `ros_dani/scripts/dani_serial.py`

(Called `teleop.py` in ROS 1. It is not a teleop: keyboard driving is `teleop_twist_keyboard`.)

| Direction | Topic | Type | Description |
|-----------|-------|------|-------------|
| Subscribe | `/cmd_vel` | `geometry_msgs/Twist` | Body velocity command |
| Publish | `/dani/enc` | `std_msgs/Float64MultiArray` | `[t_ms, counts_R, counts_L, pwm_R, pwm_L]` exactly as sent by the MCU |
| Publish | `/dani/joint_states` | `sensor_msgs/JointState` | names `[left, right]`; wheel angle [rad]; speed from counts / MCU time [rad/s]; `effort` = PWM duty in [−1, 1], **not a torque** |
| Publish | `/dani/pwm` | `std_msgs/Float64MultiArray` | `[pwm_left, pwm_right]` duty in [−1, 1] (channel 1 = left, as in the mini rover); stands in for the motor current |
| Publish | `/dani/cmd_wheels` | `std_msgs/Float64MultiArray` | `[ω_R, ω_L]` setpoints actually sent [rad/s], clamped to ±6 |
| Publish | `/wheel_velocities` | `geometry_msgs/Twist` | Body velocity from the encoder counts |

`(v, ω)` → wheel speeds with differential-drive kinematics, `ω_R = v/r + ω·b/r`, `ω_L = v/r − ω·b/r`.

Parameters (`config/dani.yaml`): `wheel_radius` 0.05 m, `half_track` 0.19 m (nominal, to be measured; in ROS 1 the node defaulted to 0.5 and 1.0 unless the launch file set them), `baud` 115200, `stream` true, `cmd_timeout` 0 (off; a value > 0 stops the wheels when `/cmd_vel` stops for that long — leave it off with `teleop_twist_keyboard`, which publishes only on key presses). The port is the launch argument `port`.

**If `/dani/enc`, `/dani/joint_states` and `/dani/pwm` are silent:** they are published only for `ENC` lines, which need firmware a828157 or later on the STM32. The node sends `STREAM/1/` again every 2 s while no `ENC` arrives, and after 5 s it logs the cause: VEL replies but no `ENC` means old firmware (rebuild `DaNI-ST-Drivers` in Keil and flash it); no reply at all points to the port, baud rate or cable. If the USB link drops, the node reopens the port every second and asks for the stream again.

#### `odometry` — `ros_dani/src/dani_odom.cpp`

| Direction | Topic / Frame | Type | Description |
|-----------|---------------|------|-------------|
| Subscribe | `/wheel_velocities` | `geometry_msgs/Twist` | Body velocity |
| Publish | `/odom` | `nav_msgs/Odometry` | Pose + velocity with covariance |
| Broadcast | `odom → base_link` | TF | Transform for the navigation stack (`publish_tf`) |

Same integration and covariance propagation (slip model, `k = 0.01`) as the ROS 1 node; `r` and `b` are now parameters. The first message only initialises the clock (in ROS 1 the first `dt` ran from the node start).

#### `kiss_icp_node` — `dani_kiss_icp/src/kiss_icp_2d_node.cpp`

The KISS-ICP algorithm is the unmodified C++ core of [PRBonn/kiss-icp](https://github.com/PRBonn/kiss-icp) v1.3.0 (MIT), fetched with git at build time. Only the ROS node is ours, because the official ROS 2 wrapper needs Humble or newer (`rclcpp_components` targets, C++20, CMake ≥ 3.24) and takes only `PointCloud2`. The node turns each `LaserScan` beam into a point `(r cos a, r sin a, 0)`, which is how ENEL-SINDy checked KISS-ICP on 2D scans (`tools/kiss2d_synthetic_check.py`), and keeps the official interface:

| Direction | Topic / Frame | Type | Description |
|-----------|---------------|------|-------------|
| Subscribe | `/scan` | `sensor_msgs/LaserScan` | TG50 scans (best-effort QoS) |
| Publish | `/kiss/odometry` | `nav_msgs/Odometry` | Pose of `base_link` in `kiss_odom`; twist = last increment / scan period |
| Service | `/kiss/reset` | `std_srvs/Empty` | Clears the local map and the pose |
| Broadcast | `kiss_odom → base_link` | TF | Only with `publish_odom_tf: true` (off: `/odom` already publishes TF for `base_link`) |

Parameters (`dani_kiss_icp/config/kiss_icp_tg50.yaml`) keep the names of the KISS-ICP config file; defaults as in the ENEL synthetic check: `data.deskew: false`, `data.max_range: 20.0` (use 50 in long corridors), `mapping.voxel_size: 0.05`. The pose is moved from the LiDAR to `base_link` with the static TF `base_link → laser_frame`, so set the LiDAR mounting in `lidar.launch.py` (`lidar_x/y/z/yaw`). Like any 2D method it degrades along featureless corridors.

#### `bag_recorder` — `ros_dani/scripts/bag_recorder.py`

Records runs with the same layout as the ENEL-SINDy mini-rover bags: one rosbag2 folder per run in **MCAP** storage,

```
~/bags/11dic_lab_recto_15cms_1/
├── 11dic_lab_recto_15cms_1_0.mcap
└── metadata.yaml
```

named `<day><month>_<place>_<manoeuvre>_<parameter>_<side>_<repetition>` (ENEL-SINDy `docs/EXPERIMENT_PROTOCOL.md`, section 5): give only the part after the place (`recto_15cms`, `arco_u05_v15_izq`, `pivote_w30_der`) and the node adds the date, the place (launch argument `place`) and the next free repetition, so a bag is never overwritten. When a run stops it appends a row to `~/bags/notas_sesion.csv` (bag, start/end time, duration, place, surface, manoeuvre, repetition, median non-zero `v_cmd`/`w_cmd`; battery voltage and incidents are left for the operator).

Recorded topics (`config/dani.yaml`, `extra_topics` adds more, e.g. `/camera/imu`):

| Topic | Mini rover (ENEL-SINDy) equivalent |
|-------|------------------------------------|
| `/cmd_vel`, `/odom`, `/kiss/odometry` | same topics |
| `/dani/enc`, `/dani/joint_states` | `/encoder_speed` |
| `/dani/pwm` | `/motor_amps` (no current sensor) |
| `/dani/cmd_wheels`, `/wheel_velocities` | — |
| `/scan`, `/tf`, `/tf_static` | — (raw scans, to recompute KISS-ICP offline) |

Start and stop callbacks:

| Interface | Name | Type | Use |
|-----------|------|------|-----|
| Topic | `/dani/record` | `std_msgs/String` | `"<name>"` starts a run, `"stop"` (or `""`) stops it; repeats are ignored |
| Service | `/dani/record/start` | `std_srvs/Trigger` | starts a run named with the parameter `run` |
| Service | `/dani/record/stop` | `std_srvs/Trigger` | stops the current run |
| Topic | `/dani/record/status` | `std_msgs/String` (latched) | `recording <name>` or `idle` |

From a terminal, use `record.py`; it waits for the recorder before publishing, because in Foxy `ros2 topic pub --once` can exit before the subscription is matched and the message is lost:

```bash
ros2 run ros_dani record.py recto_15cms
```

```bash
ros2 run ros_dani record.py stop
```

The bag is written by `ros2 bag record -s mcap`, stopped with SIGINT so `metadata.yaml` is complete. `config/qos_overrides.yaml` makes the recorder subscribe to `/scan` as best effort: Foxy's recorder does not match the YDLidar's best-effort publisher on its own and would record no scans. Foxy writes `metadata.yaml` version 4 (the mini-rover bags were recorded with Jazzy, version 9); the MCAP files are read the same way by the `mcap` / `mcap-ros2-support` reader of ENEL-SINDy `extract_bags.py`, which needs its own DaNI loader for the `/dani/*` topics.

### Launch

| Launch file | Starts |
|-------------|--------|
| `ros_dani dani.launch.py` | `serial`, `odometry` (and `teleop_twist_keyboard` in an xterm with `teleop:=true`) — replaces `launch_dani.launch` |
| `ros_dani lidar.launch.py` | YDLidar TG50 driver and the static TF `base_link → laser_frame` |
| `dani_kiss_icp kiss_icp_2d.launch.py` | KISS-ICP on `/scan` |
| `ros_dani dani_record.launch.py` | all of the above plus `bag_recorder` — replaces `dani_record.launch` |

A data session:

```bash
ros2 launch ros_dani dani_record.launch.py place:=lab surface:=losa_A lidar_z:=0.20
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
ros2 run ros_dani record.py recto_15cms
```

```bash
ros2 run ros_dani record.py stop
```

Launch arguments of `dani_record.launch.py`: `port` (STM32 bridge, default below), `lidar` (true), `lidar_port` (TG50 adapter, default below), `lidar_x/y/z/yaw` (LiDAR mounting from `base_link`, m and rad; measure it), `kiss` (true), `teleop` (false), `bag_dir` (`~/bags`), `place` (`lab`), `surface`, `record` (false) and `run`: `record:=true run:=recto_15cms` records from the start. In Foxy a parameter in a YAML file wins over the same parameter passed from a launch file, so the port, `bag_dir`, `place`, `surface` and `run` are only launch arguments.

Commanded runs are more repeatable than the keyboard. In Foxy, `ros2 topic pub` needs the full type name:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}, angular: {z: 0.0}}'
```

Both USB-serial bridges (STM32 and TG50) are Silicon Labs CP2102 with the same serial number (`0001`), so they can swap `ttyUSB0`/`ttyUSB1` between boots and `/dev/serial/by-id/` keeps only one link for the two. A udev rule tells them apart by USB socket and gives them fixed names, which are the launch defaults:

| Device | Launch argument | Name (default) | USB socket (`ID_PATH`) |
|---|---|---|---|
| STM32 (CP2102 bridge) | `port` | `/dev/dani_mcu` | `platform-70090000.xusb-usb-0:2:1.0` |
| YDLidar TG50 (CP2102 adapter, through the USB hub) | `lidar_port` | `/dev/ydlidar` | `platform-70090000.xusb-usb-0:3.2:1.0` |

Install it once on the Jetson:

```bash
sudo cp ~/ros2_ws/src/DaNILo/ros_dani/udev/99-dani.rules /etc/udev/rules.d/
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty && sudo udevadm settle && ls -l /dev/dani_mcu /dev/ydlidar
```

The names hold across reboots and reconnections as long as each cable stays in the same USB socket. If a cable moves (or on another computer), stop the launch and regenerate the rule:

```bash
ros2 run ros_dani find_ports.py --udev
```

`find_ports.py` sends `VEL/` at 115 200 baud (the MCU answers `VEL,...`) and the YDLidar device-info command at 512 000 baud (the LiDAR answers `A5 5A`) on every `/dev/ttyUSB*` and `/dev/ttyACM*`. It prints which port is which (with its `/dev/serial/by-path/` name, usable as `port:=`/`lidar_port:=` without the rule) and, with `--udev`, writes `./99-dani.rules` for the sockets it found and prints the commands to install it.

### Topic Graph

```
[Keyboard] teleop_twist_keyboard
    ▼
/cmd_vel ──▶ serial (dani_serial.py) ──RM/STREAM──▶ STM32 (PID @ 500 Hz)
                 ▲                                     │ ENC @ 50 Hz
                 └─────────────────────────────────────┘
    /dani/enc, /dani/joint_states, /dani/pwm, /dani/cmd_wheels, /wheel_velocities
                                                              ▼
                                      odometry ──▶ /odom + TF odom → base_link
/scan (ydlidar_ros2_driver) ──▶ kiss_icp_node ──▶ /kiss/odometry
```

---

## SLAM — YDLidar TG50

For a map, [`slam_toolbox`](https://github.com/SteveMacenski/slam_toolbox) is available for Foxy (`sudo apt install ros-foxy-slam-toolbox`) and uses `/scan`, `/odom` and the TF tree published above:

```bash
ros2 launch slam_toolbox online_async_launch.py
```

For kinematic identification the reference must not use wheel odometry, so it is KISS-ICP (`/kiss/odometry`, or offline from the recorded `/scan`), as in ENEL-SINDy.

---

## Optional — Intel RealSense D435i

An [Intel RealSense D435i](https://www.realsenseai.com/products/depth-camera-d435i/) depth camera can be mounted on the robot for RGB-D perception or visual odometry.

### Installation and launch (ROS 2 Foxy)

```bash
sudo apt install ros-foxy-realsense2-camera
```

```bash
ros2 launch realsense2_camera rs_launch.py
```

This publishes color, depth and IMU topics under `/camera/`. Publish a `base_link → camera_link` static transform for the physical mounting, and add `/camera/imu` to `extra_topics` of `bag_recorder` to record the gyroscope. On a Jetson, librealsense may have to be built from source ([installation guide](https://github.com/IntelRealSense/librealsense/blob/master/doc/installation.md)).

---

## Building

### Firmware

1. Open `DaNI-ST-Drivers/PITSCO.uvprojx` in Keil MDK.
2. Build (F7) and flash (F8) to the STM32F4 Discovery board.

The build outputs (`Objects/`, `Listings/`, including `PITSCO.axf`) are not in the repository: Keil creates them on the first build. Until 2026-12-12 an April 2026 `PITSCO.axf` without the `ENC` telemetry was tracked, so a *Download* without building flashed the old firmware.

### ROS 2 workspace (Ubuntu 20.04, Foxy)

Foxy is end-of-life, but `packages.ros.org` still serves its packages. With ROS 2 Foxy installed:

```bash
sudo apt install python3-colcon-common-extensions python3-vcstool python3-serial libeigen3-dev libtbb-dev ros-foxy-rosbag2-storage-mcap ros-foxy-teleop-twist-keyboard
```

```bash
mkdir -p ~/dani_ws/src && cd ~/dani_ws/src && git clone -b ros2 https://github.com/LSDC-FISICC/DaNILo.git && vcs import < DaNILo/dani.repos
```

The YDLidar SDK is a plain CMake library; install it once:

```bash
cd ~/dani_ws/src/YDLidar-SDK && mkdir -p build && cd build && cmake .. && make -j4 && sudo make install && sudo ldconfig
```

```bash
cd ~/dani_ws && rm -rf src/YDLidar-SDK && source /opt/ros/foxy/setup.bash && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

```bash
source ~/dani_ws/install/setup.bash
```

`dani_kiss_icp` downloads the KISS-ICP core, Sophus and robin-map with git the first time it is configured. To build offline, pass local checkouts with `-DFETCHCONTENT_SOURCE_DIR_KISS_ICP=…`, `-DFETCHCONTENT_SOURCE_DIR_SOPHUS=…` and `-DFETCHCONTENT_SOURCE_DIR_ROBIN_MAP=…`. Everything builds with the Ubuntu 20.04 toolchain (CMake 3.16, Eigen 3.3, TBB 2020) and GCC 7, 8 or 9. Jetson images often default to GCC 7 or 8, whose libstdc++ lacks `std::transform_reduce`; `dani_kiss_icp` detects that and compiles KISS-ICP's `Registration.cpp` with an equivalent helper (`include/dani_kiss_icp/transform_reduce_compat.hpp`).

### Docker (optional)

Not needed on the robot: the Jetson runs Foxy natively with the workspace above. The image is for PCs whose Ubuntu (22.04, 24.04) cannot install Foxy, for example to replay bags or test changes on a laptop.

```bash
docker build -t danilo:foxy -f docker/Dockerfile .
```

```bash
docker run -it --rm --network host --privileged -v /dev:/dev -v ~/bags:/root/bags danilo:foxy ros2 launch ros_dani dani_record.launch.py
```

`ros:foxy-ros-base` has amd64 and arm64 images.

---

## Dependencies

| Layer | Dependency |
|-------|-----------|
| Firmware | Keil MDK, CMSIS-DSP, ARM CMSIS-RTOS |
| ROS 2 (Foxy) | `rclcpp`, `rclpy`, `tf2_ros`, `nav_msgs`, `sensor_msgs`, `std_srvs`, `rosbag2_storage_mcap`, [`teleop_twist_keyboard`](https://github.com/ros2/teleop_twist_keyboard) |
| LiDAR | [`ydlidar_ros2_driver`](https://github.com/YDLIDAR/ydlidar_ros2_driver) (`master`) and [`YDLidar-SDK`](https://github.com/YDLIDAR/YDLidar-SDK) |
| LiDAR odometry | [KISS-ICP](https://github.com/PRBonn/kiss-icp) C++ core v1.3.0, Sophus 1.24.6, robin-map 1.4.0 (fetched by `dani_kiss_icp`), TBB (`libtbb-dev`) |
| Build | Eigen3 (`libeigen3-dev`), colcon, vcstool, pyserial |
| ROS 2 (optional) | `realsense2_camera`, `slam_toolbox` |

---

## License

See individual component subdirectories for their respective licenses. The PID library (`DaNI-ST-Drivers/PID-Library-main/`) is distributed under its own open-source license.
