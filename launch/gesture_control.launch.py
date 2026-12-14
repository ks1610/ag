"""Launch the gesture-to-servo controller from a standalone repository.

This launch file intentionally uses ExecuteProcess and an absolute script
path, so ag-interact does not need to become a colcon package and ~/ag is
not modified. Invoke with:
  ros2 launch /home/raspberrypi/ag-interact/ag/launch/gesture_control.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    controller_script = os.path.join(
        repo_root, "scripts", "gesture_servo_controller.py"
    )

    return LaunchDescription([
        DeclareLaunchArgument("gesture_topic", default_value="/gesture/recognized"),
        DeclareLaunchArgument("command_topic", default_value="/gripper/command"),
        DeclareLaunchArgument("wave_cycles", default_value="3"),
        ExecuteProcess(
            cmd=[
                "python3", controller_script,
                "--ros-args",
                "-p", ["gesture_topic:=", LaunchConfiguration("gesture_topic")],
                "-p", ["command_topic:=", LaunchConfiguration("command_topic")],
                "-p", ["wave_cycles:=", LaunchConfiguration("wave_cycles")],
            ],
            cwd=repo_root,
            output="screen",
        ),
    ])
