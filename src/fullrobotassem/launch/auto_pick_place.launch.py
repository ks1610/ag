"""
auto_pick_place.launch.py

Run the pick-and-place mission using an already-running
navigation_real.launch.py.

Usage:
  ros2 launch fullrobotassem auto_pick_place.launch.py

Mission:
  POS1 -> detect box -> center box -> fixed straight approach
  -> PICK -> POS2 -> RELEASE -> COMPLETE
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = "fullrobotassem"

    # Floating-point mission parameters.
    float_args = [
        # POS1 from the new /amcl_pose measurement.
        ('pos1_x', '0.0006947275'),
        ('pos1_y', '-0.1643142136'),
        ('pos1_yaw', '-0.5103701'),

        # POS2 from the new /amcl_pose measurement.
        ("pos2_x", "0.0008995270591915902"),
        ("pos2_y", "-1.4308673145040294"),
        ("pos2_yaw", "-0.317614"),

        # Fixed straight approach after visual centering.
        ("forward_distance", "0.5"),
        ("drive_speed", "0.08"),

        # navigation_real.launch.py is already running.
        ("startup_delay", "0.0"),

        # YOLO threshold and centering parameters.
        ("confidence", "0.8"),
        ("center_tolerance_px", "25.0"),
        ("center_kp", "0.5"),
        ("center_max_w", "0.30"),
        ("center_timeout", "30.0"),
        ("detection_timeout", "60.0"),
        ("camera_turn_sign", "-1.0"),
    ]

    int_args = [
        ("camera_index", "0"),
        ("camera_width", "640"),
        ("camera_height", "480"),
        ("image_size", "320"),
        ("center_stable_frames", "5"),
    ]

    string_args = [
        ("model_path", "~/ag/model/best.pt"),
        ("cmd_vel_topic", "/cmd_vel_smoothed"),
    ]

    bool_args = [
        ("align_yaw", "true"),
    ]

    declarations = []

    for name, default_value in float_args:
        declarations.append(
            DeclareLaunchArgument(name, default_value=default_value)
        )

    for name, default_value in int_args:
        declarations.append(
            DeclareLaunchArgument(name, default_value=default_value)
        )

    for name, default_value in string_args:
        declarations.append(
            DeclareLaunchArgument(name, default_value=default_value)
        )

    for name, default_value in bool_args:
        declarations.append(
            DeclareLaunchArgument(name, default_value=default_value)
        )

    parameters = {}

    for name, _ in float_args:
        parameters[name] = ParameterValue(
            LaunchConfiguration(name),
            value_type=float,
        )

    for name, _ in int_args:
        parameters[name] = ParameterValue(
            LaunchConfiguration(name),
            value_type=int,
        )

    for name, _ in string_args:
        parameters[name] = LaunchConfiguration(name)

    for name, _ in bool_args:
        parameters[name] = ParameterValue(
            LaunchConfiguration(name),
            value_type=bool,
        )

    mission_node = Node(
        package=package_name,
        executable="pick_place_mission.py",
        name="pick_place_mission",
        output="screen",
        parameters=[parameters],
    )

    return LaunchDescription(declarations + [mission_node])
