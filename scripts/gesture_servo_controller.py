"""
ROS 2 gesture -> servo controller.

Input:
    /gesture/recognized (std_msgs/String, JSON)

Events:
    FIST_START
    FIST_END
    WAVE

Output:
    /gripper/command (std_msgs/String)

COME_HERE is reserved for future wheel control.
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

        # -------------------------------------------------
        # ROS parameters
        # -------------------------------------------------

        self.declare_parameter(
            "gesture_topic",
            GESTURE_TOPIC,
        )

        self.declare_parameter(
            "command_topic",
            COMMAND_TOPIC,
        )

        self.declare_parameter(
            "wave_cycles",
            WAVE_CYCLES,
        )

        self.gesture_topic = (
            self.get_parameter("gesture_topic").value
        )

        self.command_topic = (
            self.get_parameter("command_topic").value
        )

        self.wave_cycles = int(
            self.get_parameter("wave_cycles").value
        )

        # -------------------------------------------------
        # ROS publisher / subscriber
        # -------------------------------------------------

        self.publisher = self.create_publisher(
            String,
            self.command_topic,
            10,
        )

        self.gesture_sub = self.create_subscription(
            String,
            self.gesture_topic,
            self.gesture_callback,
            10,
        )

        # -------------------------------------------------
        # Servo state
        # -------------------------------------------------

        # Đây là vị trí giả định, không phải phản hồi encoder.
        self.angles = dict(STARTUP_ANGLES)

        self.steps = deque()

        self.busy = False
        self.wait_until = 0.0
        self.current_step = None

        # Lưu tay đang giữ FIST.
        self.active_fist_hand = None

        # Nếu FIST_END xuất hiện khi servo đang chạy,
        # sẽ trả về START ngay khi chuỗi hiện tại hoàn thành.
        self.pending_fist_release = False

        self.create_timer(
            0.02,
            self.run_sequence,
        )

        # -------------------------------------------------
        # Log
        # -------------------------------------------------

        self.get_logger().warn(
            "Startup position assumption: "
            + ", ".join(
                f"S{k}={v}deg"
                for k, v in self.angles.items()
            )
        )

        self.get_logger().warn(
            "Servo positions are estimated from command timing; "
            "there is no physical angle feedback."
        )

        self.get_logger().info(
            f"Subscribed to {self.gesture_topic}; "
            f"publishing to {self.command_topic}"
        )

    # =====================================================
    # SERVO COMMAND
    # =====================================================

    def publish_servo(self, channel, degree):

        msg = String()

        msg.data = f"servo {channel} {degree}"

        self.publisher.publish(msg)

        self.get_logger().info(
            f"TX servo: {msg.data}"
        )

    def move_duration(self, channel, degree):

        delta = abs(
            degree - self.angles[channel]
        )

        return (
            delta / SERVO_SPEED_DEG_PER_SEC
            + SERVO_SETTLE_SECONDS
        )

    # =====================================================
    # INTERLOCK
    # =====================================================

    def is_interlock_safe(self):

        # S1 phải nhỏ hơn 90 độ.
        # S2 phải lớn hơn 90 độ.

        return (
            self.angles[1] < INTERLOCK_BOUNDARY_DEG
            and self.angles[2] > INTERLOCK_BOUNDARY_DEG
        )

    def enqueue_staging_for_s0_s3(self):

        # Đưa S2 vào vùng an toàn trước.
        self.steps.append(
            ("move", 2, 180, None)
        )

        # Sau đó đưa S1 vào vùng an toàn.
        self.steps.append(
            ("move", 1, 0, None)
        )

    # =====================================================
    # FIST START
    # =====================================================

    def enqueue_fist_start(self, handedness):

        if handedness == "Right":

            # Tay phải:
            # S2 -> 180
            # S1 -> 0
            # S0 -> 180

            self.steps.append(
                ("move", 2, 180, None)
            )

            self.steps.append(
                ("move", 1, 0, None)
            )

            self.steps.append(
                ("move", 0, 180, None)
            )

        elif handedness == "Left":

            # Tay trái:
            # S1 -> 0
            # S2 -> 180
            # S3 -> 0

            self.steps.append(
                ("move", 1, 0, None)
            )

            self.steps.append(
                ("move", 2, 180, None)
            )

            self.steps.append(
                ("move", 3, 0, None)
            )

    # =====================================================
    # FIST END - RETURN TO START
    # =====================================================

    def enqueue_fist_return(self, handedness):

        self.get_logger().info(
            f"Returning {handedness} hand to START position"
        )

        if handedness == "Right":

            # S0 phải về START khi S1/S2 vẫn ở vùng an toàn.
            self.steps.append(
                ("move", 0, STARTUP_ANGLES[0], None)
            )

        elif handedness == "Left":

            # S3 phải về START khi S1/S2 vẫn ở vùng an toàn.
            self.steps.append(
                ("move", 3, STARTUP_ANGLES[3], None)
            )

        else:

            self.get_logger().error(
                f"Cannot return to START: unknown hand {handedness}"
            )

            return

        # Sau khi S0/S3 đã về START mới khôi phục S1/S2.
        self.steps.append(
            ("move", 1, STARTUP_ANGLES[1], None)
        )

        self.steps.append(
            ("move", 2, STARTUP_ANGLES[2], None)
        )

    # =====================================================
    # WAVE
    # =====================================================

    def enqueue_wave(self):

        self.enqueue_staging_for_s0_s3()

        for _ in range(self.wave_cycles):

            self.steps.append(
                ("move", 3, WAVE_LOW_DEG, None)
            )

            self.steps.append(
                ("dwell", WAVE_DWELL_SECONDS, None, None)
            )

            self.steps.append(
                ("move", 3, WAVE_HIGH_DEG, None)
            )

            self.steps.append(
                ("dwell", WAVE_DWELL_SECONDS, None, None)
            )

        # Giữ nguyên hành vi WAVE hiện tại:
        # S2 trở về 0 sau khi hoàn thành dao động.
        self.steps.append(
            ("move", 2, STARTUP_ANGLES[2], None)
        )

    # =====================================================
    # EVENT CALLBACK
    # =====================================================

    def gesture_callback(self, msg):

        try:

            data = json.loads(msg.data)

            event = str(
                data.get("event", "")
            ).upper()

            gesture = str(
                data.get("gesture", "")
            ).upper()

            handedness = str(
                data.get("handedness", "Unknown")
            )

            confidence = float(
                data.get("confidence", 1.0)
            )

        except (
            json.JSONDecodeError,
            TypeError,
            ValueError,
        ) as exc:

            self.get_logger().warning(
                f"Invalid gesture payload: {exc}"
            )

            return

        self.get_logger().info(
            f"RX event={event}, gesture={gesture}, "
            f"hand={handedness}, confidence={confidence:.2f}"
        )

        if confidence < GESTURE_CONFIDENCE_MIN:

            self.get_logger().warning(
                "Gesture rejected: confidence too low"
            )

            return

        # -------------------------------------------------
        # FIST END
        # -------------------------------------------------

        if event == "FIST_END":

            if self.active_fist_hand is None:
                return

            if (
                self.busy
                or self.steps
                or self.current_step is not None
            ):

                # Không bỏ qua sự kiện thả FIST.
                self.pending_fist_release = True

                self.get_logger().info(
                    "FIST released during movement; "
                    "return to START queued"
                )

            else:

                hand_to_return = self.active_fist_hand

                self.active_fist_hand = None

                self.enqueue_fist_return(
                    hand_to_return
                )

                self.busy = bool(self.steps)

            return

        # -------------------------------------------------
        # Không nhận sự kiện mới khi đang chạy chuỗi.
        # -------------------------------------------------

        if (
            self.busy
            or self.steps
            or self.current_step is not None
        ):

            self.get_logger().warning(
                "Controller busy; new gesture ignored"
            )

            return

        # -------------------------------------------------
        # FIST START
        # -------------------------------------------------

        if event == "FIST_START":

            if self.active_fist_hand is not None:
                return

            if handedness not in ("Left", "Right"):

                self.get_logger().warning(
                    f"FIST rejected: invalid handedness {handedness}"
                )

                return

            self.active_fist_hand = handedness

            self.enqueue_fist_start(
                handedness
            )

            self.busy = bool(self.steps)

            return

        # -------------------------------------------------
        # WAVE
        # -------------------------------------------------

        if event == "WAVE" or gesture == "WAVE":

            # Không chạy WAVE khi tay đang được giữ ở tư thế FIST.
            if self.active_fist_hand is not None:

                self.get_logger().warning(
                    "WAVE ignored while FIST is active"
                )

                return

            self.enqueue_wave()

            self.busy = bool(self.steps)

            return

        # -------------------------------------------------
        # COME_HERE
        # -------------------------------------------------

        if gesture == "COME_HERE":

            self.get_logger().info(
                "COME_HERE reserved for future wheel control."
            )

            return

        self.get_logger().info(
            f"Unsupported event ignored: {event}/{gesture}"
        )

    # =====================================================
    # SEQUENCE EXECUTION
    # =====================================================

    def run_sequence(self):

        now = time.monotonic()

        # -------------------------------------------------
        # Kiểm tra bước đang thực hiện
        # -------------------------------------------------

        if self.current_step is not None:

            if now < self.wait_until:
                return

            if self.current_step[0] == "move":

                _, channel, degree, _ = self.current_step

                self.angles[channel] = degree

            self.current_step = None

        # -------------------------------------------------
        # Nếu hết chuỗi hiện tại
        # -------------------------------------------------

        if not self.steps:

            if self.busy:

                self.busy = False

                self.get_logger().info(
                    "Gesture sequence completed"
                )

            # FIST_END xuất hiện trong lúc đang chạy:
            # sau khi chuỗi hiện tại xong, lập tức về START.
            if (
                self.pending_fist_release
                and self.active_fist_hand is not None
            ):

                hand_to_return = self.active_fist_hand

                self.active_fist_hand = None
                self.pending_fist_release = False

                self.enqueue_fist_return(
                    hand_to_return
                )

                self.busy = bool(self.steps)

            return

        # -------------------------------------------------
        # Lấy bước tiếp theo
        # -------------------------------------------------

        step = self.steps.popleft()

        kind = step[0]

        # -------------------------------------------------
        # MOVE
        # -------------------------------------------------

        if kind == "move":

            _, channel, degree, _ = step

            # Kiểm tra interlock ngay trước lệnh servo.
            if channel in (0, 3):

                if not self.is_interlock_safe():

                    self.get_logger().error(
                        f"INTERLOCK BLOCKED: S{channel}; "
                        f"S1={self.angles[1]}, "
                        f"S2={self.angles[2]}"
                    )

                    self.steps.clear()
                    self.busy = False
                    self.current_step = None

                    return

            duration = self.move_duration(
                channel,
                degree,
            )

            self.publish_servo(
                channel,
                degree,
            )

            self.current_step = (
                "move",
                channel,
                degree,
                None,
            )

            self.wait_until = now + duration

        # -------------------------------------------------
        # DWELL
        # -------------------------------------------------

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
