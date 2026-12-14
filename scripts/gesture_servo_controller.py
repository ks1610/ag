"""
UDP -> ROS 2 -> serial_bridge gesture servo controller.

Receives JSON UDP messages from gesture_socket_sender.py and publishes
servo commands to /gripper/command. Does not modify serial_bridge.py.

Run after sourcing ROS 2 and the workspace:
    python3 scripts/gesture_servo_controller.py
"""
import json
import socket
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from servo_config import (
    UDP_HOST,
    UDP_PORT,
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

        self.publisher = self.create_publisher(
            String, "/gripper/command", 10
        )

        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp.bind((UDP_HOST, UDP_PORT))
        self.udp.setblocking(False)

        self.angles = dict(STARTUP_ANGLES)
        self.steps = deque()
        self.busy = False
        self.wait_until = 0.0
        self.current_step = None

        self.create_timer(0.02, self.poll_udp)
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
            f"Listening UDP {UDP_HOST}:{UDP_PORT}; publishing to /gripper/command"
        )

    def publish_servo(self, channel, degree):
        msg = String()
        msg.data = f"servo {channel} {degree}"
        self.publisher.publish(msg)
        self.get_logger().info(f"TX servo: {msg.data}")

    def move_duration(self, channel, degree):
        delta = abs(degree - self.angles[channel])
        return delta / SERVO_SPEED_DEG_PER_SEC + SERVO_SETTLE_SECONDS

    def enqueue_move(self, channel, degree, label=None):
        degree = int(degree)
        if channel in (0, 3) and not self.is_interlock_safe():
            self.get_logger().error(
                f"INTERLOCK BLOCKED: cannot move S{channel}; "
                f"estimated S1={self.angles[1]} S2={self.angles[2]}"
            )
            return False

        duration = self.move_duration(channel, degree)
        self.steps.append((channel, degree, duration, label))
        return True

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
            for _ in range(WAVE_CYCLES):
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

    def poll_udp(self):
        # Drain the socket; discard stale datagrams while a motion is active.
        while True:
            try:
                raw, _ = self.udp.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError as exc:
                self.get_logger().error(f"UDP receive error: {exc}")
                break

            try:
                data = json.loads(raw.decode("utf-8"))
                gesture = str(data.get("gesture", "")).upper()
                handedness = str(data.get("handedness", "Unknown"))
                confidence = float(data.get("confidence", 0.0))
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
                self.get_logger().warn(f"Invalid UDP payload: {exc}")
                continue

            self.get_logger().info(
                f"RX gesture={gesture}, hand={handedness}, confidence={confidence:.2f}"
            )

            if confidence < GESTURE_CONFIDENCE_MIN:
                self.get_logger().warn("Gesture rejected: confidence too low")
                continue

            if self.busy or self.steps:
                self.get_logger().warn("Controller busy; gesture ignored")
                continue

            if gesture not in ("WAVE", "THUMBS_UP"):
                self.get_logger().info(f"Gesture {gesture} is not mapped to servo")
                continue

            self.enqueue_gesture(gesture, handedness)
            if self.steps:
                self.busy = True

    def run_sequence(self):
        import time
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

    def destroy_node(self):
        try:
            self.udp.close()
        finally:
            super().destroy_node()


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
