"""KISS-ICP on a 2D LaserScan: ros2 launch dani_kiss_icp kiss_icp_2d.launch.py scan:=/scan"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('dani_kiss_icp'), 'config', 'kiss_icp_tg50.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('scan', default_value='/scan'),
        DeclareLaunchArgument('config', default_value=default_cfg),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='dani_kiss_icp', executable='kiss_icp_2d_node', name='kiss_icp_node', output='screen',
             parameters=[LaunchConfiguration('config'), {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=[('scan', LaunchConfiguration('scan'))]),
    ])
