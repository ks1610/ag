"""Main webcam application for five hand gestures."""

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
    PUBLISH_GESTURES,
)

from hand_detector import HandDetector
from gesture_classifier import GestureClassifier
from motion_analyzer import MotionAnalyzer


# Thời gian giữ nhãn cử chỉ động trên màn hình
DYNAMIC_LABEL_HOLD = 0.5


class GesturePublisher(Node):
    """Thin ROS 2 node: publishes only confirmed WAVE/THUMBS_UP events.

    This is the hand_gesture_recognition side of the bridge to
    scripts/gesture_servo_controller.py, which subscribes to this same
    topic and turns it into servo commands on /gripper/command for
    serial_bridge.py.
    """

    def __init__(self, topic=GESTURE_TOPIC):
        super().__init__("hand_gesture_publisher")
        self.publisher = self.create_publisher(String, topic, 10)
        self.get_logger().info(f"Publishing confirmed gestures to {topic}")

    def publish_gesture(self, gesture, handedness):
        msg = String()
        msg.data = json.dumps(
            {"gesture": gesture, "handedness": handedness or "Unknown"}
        )
        self.publisher.publish(msg)
        self.get_logger().info(f"Published: {msg.data}")


def open_camera(camera_index):
    """Mở webcam, ưu tiên DirectShow trên Windows."""

    camera = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)

    if not camera.isOpened():
        camera.release()
        camera = cv2.VideoCapture(camera_index)

    if not camera.isOpened():
        raise RuntimeError(
            f"Không thể mở camera index {camera_index}. "
            "Hãy kiểm tra CAMERA_INDEX trong config.py."
        )

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    return camera


def draw_information(frame, label, confidence, fps):
    """Hiển thị thông tin nhận diện lên webcam."""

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

    camera = open_camera(CAMERA_INDEX)

    detector = HandDetector()
    classifier = GestureClassifier()
    motion = MotionAnalyzer()

    rclpy.init()
    gesture_node = GesturePublisher()

    previous_time = time.perf_counter()

    # Lưu nhãn động gần nhất để tránh nhấp nháy.
    last_dynamic_label = None
    last_dynamic_time = 0.0

    # Nhãn cử chỉ đã publish gần nhất, dùng để chỉ publish khi
    # chuyển trạng thái (transition) thay vì mỗi frame.
    last_published_gesture = None

    print("=" * 50)
    print("HAND GESTURE RECOGNITION")
    print("=" * 50)
    print("Gestures:")
    print("  FIST       : Nam tay")
    print("  THUMBS_UP  : Ngon cai huong len")
    print("  OPEN_PALM  : Xoe ban tay")
    print("  WAVE       : Vay tay chao")
    print("  COME_HERE  : Vay goi robot")
    print("-" * 50)
    print("Nhan Q hoac ESC de thoat.")
    print("=" * 50)

    try:

        while True:

            # -------------------------------------------------
            # 1. Đọc frame từ webcam
            # -------------------------------------------------

            success, frame = camera.read()

            if not success:
                print("Khong doc duoc frame tu camera.")
                break

            # Lật ảnh để thao tác tự nhiên như soi gương.
            frame = cv2.flip(frame, 1)

            # Timestamp dùng chung cho xử lý frame hiện tại.
            timestamp = time.monotonic()

            # -------------------------------------------------
            # 2. Phát hiện bàn tay và 21 landmark
            # -------------------------------------------------

            points, handedness, frame = detector.detect(
                frame,
                draw=SHOW_LANDMARKS,
            )

            label = "NO HAND"
            confidence = 0.0

            if points is not None:

                # -------------------------------------------------
                # 3. Nhận diện tư thế bàn tay tĩnh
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
                # 4. Phân tích chuyển động giữa các frame
                # -------------------------------------------------

                dynamic_label = motion.update(
                    points=points,
                    features=features,
                    static_label=static_label,
                    frame_width=frame.shape[1],
                    timestamp=timestamp,
                )

                # -------------------------------------------------
                # 5. Ưu tiên kết quả nhận diện chuyển động
                # -------------------------------------------------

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

                # Không phát hiện bàn tay: xóa lịch sử chuyển động.
                motion.reset()

                last_dynamic_label = None
                last_dynamic_time = 0.0
                last_published_gesture = None

            # -------------------------------------------------
            # 6. Publish cử chỉ đã xác nhận lên ROS 2
            # -------------------------------------------------
            # Chỉ publish khi chuyển vào WAVE/THUMBS_UP (transition),
            # không publish lặp lại mỗi frame trong khi giữ cử chỉ.

            if label in PUBLISH_GESTURES:

                if label != last_published_gesture:
                    gesture_node.publish_gesture(label, handedness)
                    last_published_gesture = label

            else:

                last_published_gesture = None

            rclpy.spin_once(gesture_node, timeout_sec=0.0)

            # -------------------------------------------------
            # 7. Tính FPS
            # -------------------------------------------------

            current_time = time.perf_counter()
            delta_time = current_time - previous_time
            previous_time = current_time

            fps = 1.0 / delta_time if delta_time > 0 else 0.0

            # -------------------------------------------------
            # 8. Hiển thị kết quả
            # -------------------------------------------------

            draw_information(
                frame,
                label,
                confidence,
                fps,
            )

            cv2.imshow(WINDOW_NAME, frame)

            # -------------------------------------------------
            # 9. Thoát chương trình
            # -------------------------------------------------

            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break

    except KeyboardInterrupt:

        print("\nDa nhan lenh dung chuong trinh.")

    finally:

        camera.release()
        detector.close()
        cv2.destroyAllWindows()

        gesture_node.destroy_node()
        rclpy.shutdown()

        print("Da dong camera va ket thuc chuong trinh.")


if __name__ == "__main__":
    main()