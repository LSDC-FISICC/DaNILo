"""DaNILo base: serial bridge (dani_serial.py) and wheel odometry. Replaces launch_dani.launch (ROS 1).

  ros2 launch ros_dani dani.launch.py [port:=/dev/ttyUSB0] [teleop:=true]

The default port is the Jetson USB socket where the STM32 bridge is plugged
(find it with: ros2 run ros_dani find_ports.py)

teleop:=true opens teleop_twist_keyboard in an xterm (it needs its own terminal); otherwise run
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
in a second terminal.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            get_package_share_directory('ros_dani'), 'config', 'dani.yaml')),
        DeclareLaunchArgument('port', default_value='/dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0', description='STM32 serial port'),
        DeclareLaunchArgument('teleop', default_value='false', description='keyboard teleop in an xterm'),

        Node(package='ros_dani', executable='dani_serial.py', name='serial', output='screen',
             parameters=[params, {'port': LaunchConfiguration('port')}]),
        Node(package='ros_dani', executable='odometry_publisher', name='odometry', output='screen',
             parameters=[params]),
        Node(condition=IfCondition(LaunchConfiguration('teleop')),
             package='teleop_twist_keyboard', executable='teleop_twist_keyboard', name='teleop_dani',
             output='screen', prefix='xterm -e'),
    ])
