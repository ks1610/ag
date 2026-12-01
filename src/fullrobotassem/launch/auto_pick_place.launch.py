
"""
auto_pick_place.launch.py

Run the pick-and-place mission using an already running
navigation_real.launch.py.

Usage:
    ros2 launch fullrobotassem auto_pick_place.launch.py

Mission:
    Position 1
    -> Forward
    -> Pick
    -> Position 2
    -> Release
    -> Complete
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg = 'fullrobotassem'

    float_args = [
        ('pos1_x', '0.1529'),
        ('pos1_y', '-0.4181'),
        ('pos1_yaw', '-0.1788'),

        ('pos2_x', '-0.3700'),
        ('pos2_y', '-1.2189'),
        ('pos2_yaw', '0.0146'),

        ('forward_distance', '0.5'),
        ('drive_speed', '0.08'),

        # Navigation is already running before this launch.
        ('startup_delay', '0.0'),
    ]

    declared = [
        DeclareLaunchArgument(
            name,
            default_value=value
        )
        for name, value in float_args
    ]

    declared.append(
        DeclareLaunchArgument(
            'align_yaw',
            default_value='true'
        )
    )

    mission_params = {
        name: ParameterValue(
            LaunchConfiguration(name),
            value_type=float
        )
        for name, _ in float_args
    }

    mission_params['align_yaw'] = ParameterValue(
        LaunchConfiguration('align_yaw'),
        value_type=bool
    )

    mission = Node(
        package=pkg,
        executable='pick_place_mission.py',
        name='pick_place_mission',
        output='screen',
        parameters=[mission_params],
    )

    return LaunchDescription(
        declared + [mission]
    )
