"""
auto_pick_place.launch.py

Start -> position 1 -> forward 0.5 m -> pick (Arduino 1) -> position 2
      -> release (Arduino 1) -> complete

    ros2 launch fullrobotassem auto_pick_place.launch.py

Overrides, for example:
    ros2 launch fullrobotassem auto_pick_place.launch.py forward_distance:=0.4 use_rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = 'fullrobotassem'
    pkg_share = get_package_share_directory(pkg)

    # (name, default) for every float argument forwarded to the mission node
    float_args = [
        # Position 1 and 2, taken from /amcl_pose
        ('pos1_x', '0.1529'),
        ('pos1_y', '-0.4181'),
        ('pos1_yaw', '-0.1788'),
        ('pos2_x', '-0.3700'),
        ('pos2_y', '-1.2189'),
        ('pos2_yaw', '0.0146'),
        ('forward_distance', '0.5'),
        ('drive_speed', '0.08'),
        ('startup_delay', '20.0'),
    ]

    declared = [DeclareLaunchArgument(name, default_value=value)
                for name, value in float_args]
    declared += [
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='RViz on the Pi uses a lot of CPU'),
        DeclareLaunchArgument('auto_global_localize', default_value='true'),
        DeclareLaunchArgument('align_yaw', default_value='true'),
    ]

    # LiDAR + serial bridge + URDF + Nav2 + global localization (your working launch)
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'navigation_real.launch.py')
        ),
        launch_arguments={
            'use_rviz': LaunchConfiguration('use_rviz'),
            'auto_global_localize': LaunchConfiguration('auto_global_localize'),
        }.items(),
    )

    mission_params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name, _ in float_args
    }
    mission_params['align_yaw'] = ParameterValue(
        LaunchConfiguration('align_yaw'), value_type=bool)

    mission = Node(
        package=pkg,
        executable='pick_place_mission.py',
        name='pick_place_mission',
        output='screen',
        parameters=[mission_params],
    )

    ld = LaunchDescription()
    for action in declared:
        ld.add_action(action)
    ld.add_action(navigation)
    ld.add_action(mission)
    return ld