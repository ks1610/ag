# Camera
CAMERA_INDEX = 0
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720

# MediaPipe
MAX_NUM_HANDS = 1
MIN_DETECTION_CONFIDENCE = 0.65
MIN_TRACKING_CONFIDENCE = 0.60

# Static gesture
FINGER_EXTENDED_ANGLE = 155.0
FINGER_FOLDED_ANGLE = 135.0
THUMB_SPREAD_MIN = 0.75

# WAVE: consecutive-frame comparison
PALM_WIDTH_MM = 80.0

WAVE_WINDOW_SECONDS = 0.9

# Biên độ dịch chuyển ngang tối thiểu (mm)
WAVE_MIN_AMPLITUDE_MM = 35.0

# Tổng quãng đường di chuyển tối thiểu (mm)
WAVE_MIN_PATH_MM = 60.0

# Ngưỡng bỏ qua rung tay giữa hai frame (mm)
WAVE_MIN_FRAME_DELTA_MM = 4.0

# Số lần đổi hướng tối thiểu
WAVE_MIN_REVERSALS = 1

# COME_HERE
COME_HERE_EXTEND_THRESHOLD = 0.76
COME_HERE_FOLD_THRESHOLD = 0.53
COME_HERE_MIN_CYCLES = 2
COME_HERE_MAX_CYCLE_GAP = 1.2

# Display
WINDOW_NAME = "Hand Gesture Recognition"
SHOW_LANDMARKS = True

# ROS 2 bridge to scripts/gesture_servo_controller.py
# Must match GESTURE_TOPIC in scripts/servo_config.py
GESTURE_TOPIC = "/gesture/recognized"
PUBLISH_GESTURES = {"WAVE", "THUMBS_UP"}