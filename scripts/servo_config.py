"""Servo motion configuration for gesture_servo_controller.py."""

# ROS 2 bridge: hand_gesture_recognition/main.py -> gesture_servo_controller.py
# -> serial_bridge.py. These defaults match launch/gesture_control.launch.py
# and can be overridden there via the gesture_topic/command_topic launch args,
# or on the command line with --ros-args -p gesture_topic:=... etc.
# Must match GESTURE_TOPIC in hand_gesture_recognition/config.py.
GESTURE_TOPIC = "/gesture/recognized"
COMMAND_TOPIC = "/gripper/command"

GESTURE_CONFIDENCE_MIN = 0.80

# Assumed startup/home positions. These are estimates, not physical feedback.
STARTUP_ANGLES = {
    0: 0,
    1: 180,
    2: 0,
    3: 0,
}

# Conservative timing model: movement time = angle delta / speed + settle.
SERVO_SPEED_DEG_PER_SEC = 90.0
SERVO_SETTLE_SECONDS = 0.50

# WAVE performs three complete low/high oscillations by default.
WAVE_CYCLES = 3
WAVE_LOW_DEG = 70
WAVE_HIGH_DEG = 100
WAVE_DWELL_SECONDS = 0.35

# Interlock zones, inclusive:
# S1 Start=180, Mid=90 -> unsafe [90, 180]
# S2 Start=0, Mid=90   -> unsafe [0, 90]
INTERLOCK_BOUNDARY_DEG = 90