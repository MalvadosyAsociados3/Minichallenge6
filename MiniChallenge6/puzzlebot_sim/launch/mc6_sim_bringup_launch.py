"""
MC6 Gazebo bringup — replaces gazebo_world_launch.py inline so we can remove
the /tf bridge from time_bridge (avoids TF conflict with our localisation node).

gazebo_puzzlebot_launch.py is still included as-is (it has no /tf bridge).

Launches:
  1. Gazebo server (gz_sim.launch.py from ros_gz_sim)
  2. time_bridge   (clock ONLY — NO /tf from Gazebo)
  3. gazebo_puzzlebot_launch.py  (xacro, spawn, per-robot bridge, image bridge)
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription,
)
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_gazebo = get_package_share_directory('puzzlebot_gazebo')

    # ── CLI-overridable arguments ─────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='obstacle_avoidance_4.world',
        description='Gazebo world file inside puzzlebot_gazebo/worlds/',
    )
    pause_arg = DeclareLaunchArgument(
        'pause',
        default_value='false',
        description='Start Gazebo paused (true/false)',
    )
    verbosity_arg = DeclareLaunchArgument(
        'verbosity',
        default_value='4',
        description='Gazebo log verbosity (0-4)',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock from Gazebo',
    )

    world = LaunchConfiguration('world')
    pause = LaunchConfiguration('pause')
    verbosity = LaunchConfiguration('verbosity')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # ── Environment variables (from gazebo_world_launch.py) ───────────
    world_path = PathJoinSubstitution([pkg_gazebo, 'worlds', world])
    gazebo_models_path = os.path.join(pkg_gazebo, 'models')
    gazebo_plugins_path = os.path.join(pkg_gazebo, 'plugins')
    gazebo_media_path = os.path.join(gazebo_models_path, 'models', 'media', 'materials')

    set_gazebo_resources = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{gazebo_models_path}:{gazebo_media_path}",
    )
    set_gazebo_plugins = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=f"{gazebo_plugins_path}",
    )

    # ── 1. Gazebo server ──────────────────────────────────────────────
    gz_launch_path = PathJoinSubstitution(
        [pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py']
    )

    start_gazebo_run = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={
            'gz_args': ['-r ', '-v ', verbosity, ' ', world_path],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=UnlessCondition(pause),
    )
    start_gazebo_paused = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={
            'gz_args': ['-v ', verbosity, ' ', world_path],
            'on_exit_shutdown': 'true',
            'pause': 'true',
        }.items(),
        condition=IfCondition(pause),
    )

    # ── 2. time_bridge: clock ONLY (NO /tf — localisation owns that) ─
    time_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='time_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    # ── 3. Spawn robot + per-robot bridge ─────────────────────────────
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'gazebo_puzzlebot_launch.py')
        ),
        launch_arguments={
            'robot': 'puzzlebot_jetson_lidar_ed',
            'robot_name': '',
            'x': '0.0',
            'y': '2.0',
            'yaw': '0.0',
            'prefix': '',
            'lidar_frame': 'laser_frame',
            'camera_frame': 'camera_link_optical',
            'tof_frame': 'tof_link',
            'use_sim_time': use_sim_time,
        }.items(),
    )

    return LaunchDescription([
        world_arg,
        pause_arg,
        verbosity_arg,
        use_sim_time_arg,
        set_gazebo_resources,
        set_gazebo_plugins,
        start_gazebo_run,
        start_gazebo_paused,
        time_bridge,
        robot_launch,
    ])
