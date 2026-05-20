"""
MINI CHALLENGE 6 — Bug 2: Gazebo + reactive navigation (all-in-one).

Launches:
  1. mc6_sim_bringup_launch.py  (Gazebo Garden + robot spawn + bridges)
  2. bug2_launch.py             (localisation + point_generator + bug2 + RViz)

Usage:
  ros2 launch puzzlebot_sim mc6_bug2_launch.py
  ros2 launch puzzlebot_sim mc6_bug2_launch.py world:=obstacle_avoidance_3.world
  ros2 launch puzzlebot_sim mc6_bug2_launch.py use_rviz:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_sim = get_package_share_directory('puzzlebot_sim')

    # ── Launch arguments ──────────────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='obstacle_avoidance_4.world',
        description='Gazebo world file inside puzzlebot_gazebo/worlds/',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock from Gazebo',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz (false for headless)',
    )
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_sim, 'config', 'puzzlebot_params.yaml'),
        description='YAML with node parameters',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    # ── Gazebo bringup (world + robot + bridges) ──────────────────────
    sim_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim, 'launch', 'mc6_sim_bringup_launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'pause': 'false',
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ── Bug 2 stack (localisation + point_generator + bug2 + rviz) ────
    bug2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim, 'launch', 'bug2_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': LaunchConfiguration('use_rviz'),
            'params_file': LaunchConfiguration('params_file'),
        }.items(),
    )

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        use_rviz_arg,
        params_arg,
        sim_bringup,
        bug2_launch,
    ])
