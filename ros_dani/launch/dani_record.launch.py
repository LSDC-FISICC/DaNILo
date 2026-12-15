"""DaNILo data session: base nodes, YDLidar TG50, KISS-ICP and the rosbag recorder.

  ros2 launch ros_dani dani_record.launch.py                        # recorder waits for /dani/record
  ros2 launch ros_dani dani_record.launch.py record:=true run:=recto_15cms   # records from the start

Bags go to <bag_dir>/<day><month>_<place>_<run>_<n>/ in MCAP, with the ENEL-SINDy layout (see
scripts/bag_recorder.py). Start and stop runs without restarting the launch:
  ros2 run ros_dani record.py arco_u05_v10_izq
  ros2 run ros_dani record.py stop
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    here = os.path.join(get_package_share_directory('ros_dani'), 'launch')
    kiss = os.path.join(get_package_share_directory('dani_kiss_icp'), 'launch', 'kiss_icp_2d.launch.py')
    params = os.path.join(get_package_share_directory('ros_dani'), 'config', 'dani.yaml')

    args = [
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('port', default_value='/dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0'),
        DeclareLaunchArgument('teleop', default_value='false'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/serial/by-path/platform-70090000.xusb-usb-0:3.2:1.0-port0'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.20'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
        DeclareLaunchArgument('kiss', default_value='true'),
        DeclareLaunchArgument('record', default_value='false', description='start recording at launch'),
        DeclareLaunchArgument('run', default_value='run', description='bag name used by record:=true'),
        DeclareLaunchArgument('bag_dir', default_value='~/bags'),
        DeclareLaunchArgument('place', default_value='lab'),
        DeclareLaunchArgument('surface', default_value=''),
    ]
    return LaunchDescription(args + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, 'dani.launch.py')),
                                 launch_arguments={'params_file': lc('params_file'), 'port': lc('port'),
                                                   'teleop': lc('teleop')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, 'lidar.launch.py')),
                                 condition=IfCondition(lc('lidar')),
                                 launch_arguments={k: lc(k) for k in ('lidar_port', 'lidar_x', 'lidar_y',
                                                                      'lidar_z', 'lidar_yaw')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(kiss), condition=IfCondition(lc('kiss'))),
        Node(package='ros_dani', executable='bag_recorder.py', name='bag_recorder', output='screen',
             parameters=[lc('params_file'), {'bag_dir': lc('bag_dir'), 'place': lc('place'),
                                             'surface': lc('surface'), 'run': lc('run'),
                                             'start_on_launch': lc('record')}]),
    ])
