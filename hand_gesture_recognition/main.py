"""Main webcam application for hand gesture recognition and ROS 2 publishing."""

import json
import time
import cv2
import rclpy

from rclpy.node import Node
from std_msgs.msg import String

from config import (
    CAMERA_INDEX,
    FRAME_WIDTH,
    FRAME_HEIGHT,
    WINDOW_NAME,
    SHOW_LANDMARKS,
    GESTURE_TOPIC,
)

from hand_detector import HandDetector
from gesture_classifier import GestureClassifier
from motion_analyzer import MotionAnalyzer


# Giữ nhãn WAVE trên màn hình để tránh nhấp nháy.
DYNAMIC_LABEL_HOLD = 0.5


class GesturePublisher(Node):
    """
    Publish FIST state transitions and WAVE events.

    FIST_START:
        Được gửi một lần khi nhận diện FIST.

    FIST_END:
        Được gửi khi FIST không còn xuất hiện liên tục đủ thời gian debounce.

    WAVE:
        Được gửi một lần cho mỗi lần nhận diện WAVE.
    """

    FIST_CONFIDENCE_MIN = 0.80
    FIST_RELEASE_DELAY = 0.35

    def __init__(self, topic=GESTURE_TOPIC):
        super().__init__("hand_gesture_publisher")

        self.publisher = self.create_publisher(
            String,
            topic,
            10,
        )

        self.active_fist_hand = None
        self.fist_lost_since = None

        self.wave_active = False

        self.get_logger().info(
            f"Publishing FIST/WAVE events to {topic}"
        )

    def publish_event(
        self,
        event,
        gesture,
        handedness,
        confidence,
    ):
        msg = String()

        msg.data = json.dumps({
            "event": event,
            "gesture": gesture,
            "handedness": handedness or "Unknown",
            "confidence": float(confidence),
        })

        self.publisher.publish(msg)

        self.get_logger().info(
            f"Published: {msg.data}"
        )

    def update(
        self,
        label,
        handedness,
        confidence,
        timestamp,
    ):
        """Gọi một lần sau khi xử lý mỗi frame."""

        # -------------------------------------------------
        # FIST START
        # -------------------------------------------------

        if (
            label == "FIST"
            and confidence >= self.FIST_CONFIDENCE_MIN
        ):
            self.fist_lost_since = None

            if self.active_fist_hand is None:

                self.active_fist_hand = (
                    handedness or "Unknown"
                )

                self.publish_event(
                    event="FIST_START",
                    gesture="FIST",
                    handedness=self.active_fist_hand,
                    confidence=confidence,
                )

        # -------------------------------------------------
        # FIST END
        # -------------------------------------------------

        elif self.active_fist_hand is not None:

            if self.fist_lost_since is None:

                self.fist_lost_since = timestamp

            elif (
                timestamp - self.fist_lost_since
                >= self.FIST_RELEASE_DELAY
            ):

                hand = self.active_fist_hand

                self.publish_event(
                    event="FIST_END",
                    gesture="FIST",
                    handedness=hand,
                    confidence=1.0,
                )

                self.active_fist_hand = None
                self.fist_lost_since = None

        # -------------------------------------------------
        # WAVE
        # -------------------------------------------------

        if label == "WAVE":

            if not self.wave_active:

                self.publish_event(
                    event="WAVE",
                    gesture="WAVE",
                    handedness=handedness,
                    confidence=confidence,
                )

            self.wave_active = True

        else:
            self.wave_active = False

    def release_on_shutdown(self):
        """Yêu cầu controller đưa tay về START khi tắt camera."""

        if self.active_fist_hand is not None:

            self.publish_event(
                event="FIST_END",
                gesture="FIST",
                handedness=self.active_fist_hand,
                confidence=1.0,
            )

            self.active_fist_hand = None


def open_camera(camera_index):
    """Mở webcam."""

    camera = cv2.VideoCapture(camera_index)

    if not camera.isOpened():
        camera.release()

        raise RuntimeError(
            f"Không thể mở camera index {camera_index}. "
            "Kiểm tra CAMERA_INDEX trong config.py."
        )

    camera.set(
        cv2.CAP_PROP_FRAME_WIDTH,
        FRAME_WIDTH,
    )

    camera.set(
        cv2.CAP_PROP_FRAME_HEIGHT,
        FRAME_HEIGHT,
    )

    return camera


def draw_information(frame, label, confidence, fps):
    """Hiển thị thông tin nhận diện."""

    cv2.rectangle(
        frame,
        (10, 10),
        (410, 125),
        (25, 25, 25),
        -1,
    )

    cv2.putText(
        frame,
        f"Gesture: {label}",
        (22, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.85,
        (0, 255, 0),
        2,
    )

    cv2.putText(
        frame,
        f"Confidence: {confidence:.2f}",
        (22, 78),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.60,
        (255, 255, 255),
        2,
    )

    cv2.putText(
        frame,
        f"FPS: {fps:.1f}",
        (22, 108),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (200, 200, 0),
        1,
    )


def main():

    camera = None
    detector = None
    gesture_node = None

    try:

        # -------------------------------------------------
        # 1. Khởi tạo camera và các module nhận diện
        # -------------------------------------------------

        camera = open_camera(CAMERA_INDEX)

        detector = HandDetector()
        classifier = GestureClassifier()
        motion = MotionAnalyzer()

        # -------------------------------------------------
        # 2. Khởi tạo ROS 2
        # -------------------------------------------------

        rclpy.init()

        gesture_node = GesturePublisher()

        previous_time = time.perf_counter()

        last_dynamic_label = None
        last_dynamic_time = 0.0

        print("=" * 50)
        print("HAND GESTURE RECOGNITION")
        print("=" * 50)
        print("Gestures:")
        print("  FIST       : Nam tay - dieu khien servo")
        print("  WAVE       : Vay tay - dieu khien servo")
        print("  COME_HERE  : Danh dau cho dieu khien banh xe sau nay")
        print("  OPEN_PALM  : Xoe ban tay")
        print("-" * 50)
        print("Nhan Q hoac ESC de thoat.")
        print("=" * 50)

        # -------------------------------------------------
        # 3. Main camera loop
        # -------------------------------------------------

        while rclpy.ok():

            success, frame = camera.read()

            if not success:
                print("Khong doc duoc frame tu camera.")
                break

            # Lật ảnh để thao tác như soi gương.
            frame = cv2.flip(frame, 1)

            timestamp = time.monotonic()

            # -------------------------------------------------
            # 4. Hand detection
            # -------------------------------------------------

            points, handedness, frame = detector.detect(
                frame,
                draw=SHOW_LANDMARKS,
            )

            label = "NO HAND"
            confidence = 0.0

            if points is not None:

                # -------------------------------------------------
                # 5. Static gesture classification
                # -------------------------------------------------

                result = classifier.classify(
                    points,
                    handedness,
                )

                static_label = result["label"]
                confidence = result["confidence"]
                features = result["features"]

                label = static_label

                # -------------------------------------------------
                # 6. Dynamic gesture recognition
                # -------------------------------------------------

                dynamic_label = motion.update(
                    points=points,
                    features=features,
                    static_label=static_label,
                    frame_width=frame.shape[1],
                    timestamp=timestamp,
                )

                if dynamic_label is not None:

                    label = dynamic_label
                    confidence = 0.90

                    last_dynamic_label = dynamic_label
                    last_dynamic_time = timestamp

                elif (
                    last_dynamic_label is not None
                    and timestamp - last_dynamic_time
                    <= DYNAMIC_LABEL_HOLD
                ):

                    label = last_dynamic_label
                    confidence = 0.90

                else:

                    last_dynamic_label = None
                    confidence = result["confidence"]

            else:

                # Không có bàn tay.
                motion.reset()

                last_dynamic_label = None
                last_dynamic_time = 0.0

            # -------------------------------------------------
            # 7. Publish gesture events
            # -------------------------------------------------

            gesture_node.update(
                label=label,
                handedness=handedness,
                confidence=confidence,
                timestamp=timestamp,
            )

            # Xử lý ROS callback mà không tạo executor riêng.
            rclpy.spin_once(
                gesture_node,
                timeout_sec=0.0,
            )

            # -------------------------------------------------
            # 8. FPS
            # -------------------------------------------------

            current_time = time.perf_counter()

            delta_time = current_time - previous_time
            previous_time = current_time

            fps = (
                1.0 / delta_time
                if delta_time > 0
                else 0.0
            )

            # -------------------------------------------------
            # 9. Display
            # -------------------------------------------------

            draw_information(
                frame,
                label,
                confidence,
                fps,
            )

            cv2.imshow(
                WINDOW_NAME,
                frame,
            )

            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break

    except KeyboardInterrupt:

        print("\nDa nhan lenh dung chuong trinh.")

    finally:

        # -------------------------------------------------
        # 10. Cleanup
        # -------------------------------------------------

        if gesture_node is not None:

            gesture_node.release_on_shutdown()

            # Cho ROS gửi sự kiện FIST_END trước khi hủy node.
            if rclpy.ok():
                rclpy.spin_once(
                    gesture_node,
                    timeout_sec=0.1,
                )

        if camera is not None:
            camera.release()

        if detector is not None:
            detector.close()

        cv2.destroyAllWindows()

        if gesture_node is not None:
            gesture_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        print("Da dong camera va ket thuc chuong trinh.")


if __name__ == "__main__":
    main()
