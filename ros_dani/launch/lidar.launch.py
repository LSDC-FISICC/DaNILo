"""YDLidar TG50 (/scan) and the static TF base_link -> laser_frame.

  ros2 launch ros_dani lidar.launch.py [lidar_port:=/dev/ttyUSB1] [lidar_x:=0.0 lidar_z:=0.20 lidar_yaw:=0.0]

The default lidar_port is the Jetson USB socket where the TG50 adapter is plugged
(find it with: ros2 run ros_dani find_ports.py).

Set lidar_x/y/z/yaw to the measured mounting of the LiDAR (metres, radians, from base_link).
Needs ydlidar_ros2_driver and the YDLidar-SDK (see dani.repos and the README).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('lidar_params', default_value=os.path.join(
            get_package_share_directory('ros_dani'), 'config', 'ydlidar_tg50.yaml')),
        DeclareLaunchArgument('lidar_port', default_value='/dev/serial/by-path/platform-70090000.xusb-usb-0:3.2:1.0-port0'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.20'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),

        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
             parameters=[lc('lidar_params'), {'port': lc('lidar_port')}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='static_tf_laser',
             arguments=[lc('lidar_x'), lc('lidar_y'), lc('lidar_z'), lc('lidar_yaw'), '0', '0',
                        'base_link', 'laser_frame']),
    ])
