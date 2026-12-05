# """
# auto_pick_place.launch.py

# Run the pick-and-place mission using an already-running
# navigation_real.launch.py.

# Usage:
#   ros2 launch fullrobotassem auto_pick_place.launch.py

# Mission:
#   POS1 -> detect box -> center box -> fixed straight approach
#   -> PICK -> POS2 -> RELEASE -> COMPLETE
# """
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    float_args = [
        ("pos1_x", "0.6709364410240704"),
        ("pos1_y", "0.16820805810837744"),
        ("pos1_yaw", "1.3291767912741348"),

        ("pos2_x", "-0.11833981912451137"),
        ("pos2_y", "-1.5197617176364373"),
        ("pos2_yaw", "-1.9633761071565952"),

        ("target_distance", "0.23"),
        ("approach_speed", "0.04"),
        ("lidar_front_half_angle_deg", "15.0"),
        ("approach_timeout", "30.0"),
        ("lidar_timeout", "2.0"),

        ("startup_delay", "0.0"),
        ("confidence", "0.8"),
        ("detection_timeout", "60.0"),

        ("yaw_tolerance", "0.05"),
        ("yaw_kp", "1.0"),
        ("max_angular_speed", "0.25"),
        ("yaw_timeout", "25.0"),

        ("gripper_timeout", "40.0"),
        ("gripper_retry_interval", "3.0"),
    ]

    int_args = [
        ("camera_index", "0"),
        ("camera_width", "640"),
        ("camera_height", "480"),
        ("image_size", "320"),
        ("gripper_max_retries", "3"),
    ]

    string_args = [
        ("model_path", "~/ag/model/best.pt"),
        ("cmd_vel_topic", "/cmd_vel_smoothed"),
        ("gripper_command_topic", "/gripper/command"),
        ("gripper_status_topic", "/gripper/status"),
    ]

    bool_args = [
        ("align_yaw", "true"),
    ]

    parameters = [
        {name: float(value) for name, value in float_args},
        {name: int(value) for name, value in int_args},
        {name: value for name, value in string_args},
        {name: value.lower() == "true" for name, value in bool_args},
    ]

    mission_node = Node(
        package="fullrobotassem",
        executable="pick_place_mission.py",
        name="pick_place_mission",
        output="screen",
        parameters=parameters,
    )

    return LaunchDescription([
        mission_node,
    ])
