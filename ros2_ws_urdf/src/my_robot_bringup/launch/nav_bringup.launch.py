import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction

def generate_launch_description():
    # --- Get Package Directories ---
    my_robot_bringup_dir = get_package_share_directory('my_robot_bringup')
    sllidar_ros2_dir = get_package_share_directory('sllidar_ros2')
    my_robot_description_dir = get_package_share_directory('my_robot_description')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # --- Launch arguments (map file is the only thing you normally change) ---
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.expanduser('~/burhan.yaml'),
        description='Full path to the saved map yaml')
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(my_robot_bringup_dir, 'config', 'nav2_params.yaml'),
        description='Nav2 parameters file')

    # --- 1. ESP32 Hardware Driver (unchanged: no extra arguments added) ---
    esp32_driver_cmd = Node(
        package='my_robot_hardware',
        executable='esp32_driver',
        name='esp32_driver',
        output='screen',
        parameters=[{'port': '/dev/esp32'}],
        respawn=True,
        respawn_delay=2.0,
    )

    # --- 2. EKF Node (only publisher of odom -> base_footprint) ---
    ekf_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_bringup_dir, 'launch', 'ekf_launch.launch.py')
        )
    )

    # --- 3. Joint State Publisher ---
    joint_state_publisher_cmd = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    # --- 4. RPLidar A1 ---
    sllidar_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sllidar_ros2_dir, 'launch', 'sllidar_a1_launch.py')
        ),
        launch_arguments={
            'serial_port': '/dev/rplidar',  # Or '/dev/ttyUSB0' if not using udev rules
            'frame_id': 'lidar_link'
        }.items()
    )
    

    # --- 5. Robot Description / TF (single robot_state_publisher, owns all static TFs) ---
    robot_description_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_description_dir, 'launch', 'display.launch.py')
        )
    )

    # # --- 6. Nav2 (map_server + AMCL + planner + controller + behaviours), real time ---
    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'false',
            'slam': 'False',
            'autostart': 'true',
        }.items()
    )

    # --- Return the Launch Description ---
    # NOTE: slam_toolbox is intentionally NOT started here - AMCL provides map -> odom.
    delayed_nav2_cmd = TimerAction(
        period=4.0,
        actions=[nav2_cmd]
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        esp32_driver_cmd,
        joint_state_publisher_cmd,
        robot_description_cmd,
        sllidar_cmd,
        ekf_cmd,
        delayed_nav2_cmd,
    ])