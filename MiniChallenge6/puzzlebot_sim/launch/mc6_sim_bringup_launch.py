"""
MC6 Gazebo bringup — parametrised wrapper around the prof's launch chain.

Copied from puzzlebot_gazebo/bringup_simulation_simple_launch.py and turned
the hard-coded Python variables into DeclareLaunchArgument so they can be
overridden from the CLI or from an IncludeLaunchDescription.

Launches:
  1. gazebo_world_launch.py   (Gazebo server + clock/tf bridge)
  2. gazebo_puzzlebot_launch.py  (xacro, spawn, per-robot bridge, image bridge)
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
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

    # ── 1. Gazebo world (server + clock/tf bridge) ────────────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'gazebo_world_launch.py')
        ),
        launch_arguments={
            'world': world,
            'pause': pause,
            'verbosity': verbosity,
        }.items(),
    )

    # ── 2. Spawn robot + per-robot bridge ─────────────────────────────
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
        gazebo_launch,
        robot_launch,
    ])
