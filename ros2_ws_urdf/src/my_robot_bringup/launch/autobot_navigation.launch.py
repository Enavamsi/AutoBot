from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = Path(get_package_share_directory('my_robot_bringup'))
    description = Path(get_package_share_directory('my_robot_description'))
    lidar = Path(get_package_share_directory('sllidar_ros2'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=str(Path.home() / 'burhan.yaml'),
            description='Path to the saved map YAML',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=str(bringup / 'config' / 'nav2_params.yaml'),
            description='Path to the AutoBot Nav2 parameters',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description / 'launch' / 'display.launch.py')),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': False}],
        ),
        Node(
            package='my_robot_hardware',
            executable='esp32_driver',
            name='esp32_driver',
            output='screen',
            parameters=[{'port': '/dev/esp32'}],
            respawn=True,
            respawn_delay=2.0,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lidar / 'launch' / 'sllidar_a1_launch.py')),
            launch_arguments={
                'serial_port': '/dev/rplidar',
                'frame_id': 'lidar_link',
            }.items(),
        ),
        # The URDF already publishes the fixed base and IMU transforms.
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[str(bringup / 'config' / 'ekf.yaml'), {'use_sim_time': False}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'false',
                'slam': 'False',
                'autostart': 'true',
                'use_composition': 'False',
            }.items(),
        ),
    ])
