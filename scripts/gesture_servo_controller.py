"""
ROS 2 gesture -> servo bridge.

Subscribes to gesture_topic (default /gesture/recognized, std_msgs/String
carrying JSON: {"gesture": "...", "handedness": "..."}), published by
hand_gesture_recognition/main.py, and publishes servo commands
("servo <channel> <degree>") to command_topic (default /gripper/command),
which serial_bridge.py already subscribes to and forwards over UART.
Does not modify serial_bridge.py.

Run directly after sourcing ROS 2 and the workspace:
    python3 scripts/gesture_servo_controller.py

Or via the launch file (recommended; sets topics as launch args):
    ros2 launch launch/gesture_control.launch.py
"""
import json
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from servo_config import (
    GESTURE_TOPIC,
    COMMAND_TOPIC,
    GESTURE_CONFIDENCE_MIN,
    STARTUP_ANGLES,
    SERVO_SPEED_DEG_PER_SEC,
    SERVO_SETTLE_SECONDS,
    WAVE_CYCLES,
    WAVE_LOW_DEG,
    WAVE_HIGH_DEG,
    WAVE_DWELL_SECONDS,
    INTERLOCK_BOUNDARY_DEG,
)


class GestureServoController(Node):
    def __init__(self):
        super().__init__("gesture_servo_controller")

        # Declared so the launch file's gesture_topic/command_topic/
        # wave_cycles launch args (see launch/gesture_control.launch.py)
        # can override the servo_config.py defaults at runtime.
        self.declare_parameter("gesture_topic", GESTURE_TOPIC)
        self.declare_parameter("command_topic", COMMAND_TOPIC)
        self.declare_parameter("wave_cycles", WAVE_CYCLES)

        self.gesture_topic = self.get_parameter("gesture_topic").value
        self.command_topic = self.get_parameter("command_topic").value
        self.wave_cycles = int(self.get_parameter("wave_cycles").value)

        self.publisher = self.create_publisher(
            String, self.command_topic, 10
        )

        self.gesture_sub = self.create_subscription(
            String, self.gesture_topic, self.gesture_callback, 10
        )

        self.angles = dict(STARTUP_ANGLES)
        self.steps = deque()
        self.busy = False
        self.wait_until = 0.0
        self.current_step = None

        self.create_timer(0.02, self.run_sequence)

        self.get_logger().warn(
            "Startup position assumption: "
            + ", ".join(f"S{k}={v}deg" for k, v in self.angles.items())
        )
        self.get_logger().warn(
            "Servo positions are estimated from command timing; "
            "there is no physical angle feedback."
        )
        self.get_logger().info(
            f"Subscribed to {self.gesture_topic}; "
            f"publishing to {self.command_topic}"
        )

    def publish_servo(self, channel, degree):
        msg = String()
        msg.data = f"servo {channel} {degree}"
        self.publisher.publish(msg)
        self.get_logger().info(f"TX servo: {msg.data}")

    def move_duration(self, channel, degree):
        delta = abs(degree - self.angles[channel])
        return delta / SERVO_SPEED_DEG_PER_SEC + SERVO_SETTLE_SECONDS

    def is_interlock_safe(self):
        # S1 must be strictly below 90; S2 strictly above 90.
        return (
            self.angles[1] < INTERLOCK_BOUNDARY_DEG
            and self.angles[2] > INTERLOCK_BOUNDARY_DEG
        )

    def enqueue_staging_for_s0_s3(self):
        # Stage S2 into its safe zone first, then S1 into its safe zone.
        # S0/S3 are not commanded until both timed moves have completed.
        self.steps.append(("move", 2, 180, None))
        self.steps.append(("move", 1, 0, None))

    def enqueue_gesture(self, gesture, handedness):
        if gesture == "WAVE":
            self.enqueue_staging_for_s0_s3()
            self.steps.append(("move", 2, 180, None))
            for _ in range(self.wave_cycles):
                self.steps.append(("move", 3, WAVE_LOW_DEG, None))
                self.steps.append(("dwell", WAVE_DWELL_SECONDS, None, None))
                self.steps.append(("move", 3, WAVE_HIGH_DEG, None))
                self.steps.append(("dwell", WAVE_DWELL_SECONDS, None, None))
            # S3 remains stationary while S2 returns; no S3 command is issued
            # while S2 is in its forbidden interval.
            self.steps.append(("move", 2, 0, None))
            return

        if gesture == "THUMBS_UP" and handedness == "Right":
            # S2 must be safe before S0 is allowed. Keep requested S1 -> S0 order.
            self.steps.append(("move", 2, 180, None))
            self.steps.append(("move", 1, 0, None))
            self.steps.append(("move", 0, 180, None))
            return

        if gesture == "THUMBS_UP" and handedness == "Left":
            # S1 staging is required before S3 can move.
            self.steps.append(("move", 1, 0, None))
            self.steps.append(("move", 2, 180, None))
            self.steps.append(("move", 3, 0, None))
            return

        self.get_logger().warn(
            f"Ignored unsupported gesture/hand: {gesture}/{handedness}"
        )

    def gesture_callback(self, msg):
        try:
            data = json.loads(msg.data)
            gesture = str(data.get("gesture", "")).upper()
            handedness = str(data.get("handedness", "Unknown"))
            # confidence is optional: hand_gesture_recognition/main.py only
            # publishes confirmed gestures, so a missing field defaults to
            # "trust the publisher" rather than rejecting the message.
            confidence = float(data.get("confidence", 1.0))
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().warn(f"Invalid gesture payload: {exc}")
            return

        self.get_logger().info(
            f"RX gesture={gesture}, hand={handedness}, confidence={confidence:.2f}"
        )

        if confidence < GESTURE_CONFIDENCE_MIN:
            self.get_logger().warn("Gesture rejected: confidence too low")
            return

        if self.busy or self.steps:
            self.get_logger().warn("Controller busy; gesture ignored")
            return

        if gesture not in ("WAVE", "THUMBS_UP"):
            self.get_logger().info(f"Gesture {gesture} is not mapped to servo")
            return

        if gesture == "THUMBS_UP" and handedness not in ("Left", "Right"):
            self.get_logger().warn(
                f"THUMBS_UP requires handedness Left or Right, got {handedness!r}"
            )
            return

        self.enqueue_gesture(gesture, handedness)
        if self.steps:
            self.busy = True

    def run_sequence(self):
        now = time.monotonic()

        if self.current_step is not None:
            if now < self.wait_until:
                return
            kind, *args = self.current_step
            if kind == "move":
                _, channel, degree, _ = self.current_step
                self.angles[channel] = degree
            self.current_step = None

        if not self.steps:
            if self.busy:
                self.busy = False
                self.get_logger().info("Gesture sequence completed")
            return

        step = self.steps.popleft()
        kind = step[0]

        if kind == "move":
            _, channel, degree, _ = step

            # Re-check the interlock immediately before every S0/S3 command.
            if channel in (0, 3) and not self.is_interlock_safe():
                self.get_logger().error(
                    f"INTERLOCK BLOCKED at execution: S{channel}; "
                    f"S1={self.angles[1]}, S2={self.angles[2]}"
                )
                self.steps.clear()
                self.busy = False
                return

            duration = self.move_duration(channel, degree)
            self.publish_servo(channel, degree)
            self.current_step = ("move", channel, degree, None)
            self.wait_until = now + duration

        elif kind == "dwell":
            duration = float(step[1])
            self.current_step = ("dwell",)
            self.wait_until = now + duration


def main(args=None):
    rclpy.init(args=args)
    node = GestureServoController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()