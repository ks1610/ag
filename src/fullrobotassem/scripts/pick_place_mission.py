#!/usr/bin/env python3
"""
pick_place_mission.py - Real-robot pick-and-place mission.

Mission:
  wait for Nav2/AMCL
  -> navigate to POS1
  -> align robot to POS1 yaw
  -> start camera + YOLOv8
  -> detect cardboard box while robot remains stationary
  -> close camera
  -> drive straight for a fixed distance measured by /odom
  -> PICK (Arduino 1)
  -> navigate to POS2
  -> RELEASE (Arduino 1)

Important:
- Camera is used only for box detection.
- No camera-based distance estimation.
- No horizontal box centering or camera-based robot rotation.
- forward_distance is measured using /odom.
"""

import math
import os
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult



DEFAULTS = {
    # POS1: Updated from /amcl_pose
    "pos1_x": 0.0006947275,
    "pos1_y": -0.1643142136,
    "pos1_yaw": -0.5103701,

    # POS2: Keep existing coordinates
    "pos2_x": 0.0008995270591915902,
    "pos2_y": -1.4308673145040294,
    "pos2_yaw": -0.317614,

    # Fixed straight-line approach after BOX detection
    "forward_distance": 0.5,
    "drive_speed": 0.08,
    "drive_timeout": 20.0,
    "cmd_vel_topic": "/cmd_vel_smoothed",

    # Nav2 / AMCL startup
    "startup_delay": 0.0,
    "localize_timeout": 60.0,
    "cov_xy_max": 0.10,
    "cov_yaw_max": 0.10,

    # Navigation
    "goal_retries": 3,
    "nav_timeout": 120.0,
    "accept_xy": 0.25,
    "settle_time": 1.0,

    # Final yaw alignment
    "align_yaw": True,
    "align_tolerance": 0.08,
    "align_max_w": 0.4,
    "align_min_w": 0.2,
    "align_kp": 1.0,
    "align_timeout": 15.0,

    # Camera / YOLO
    "camera_index": 0,
    "camera_width": 640,
    "camera_height": 480,
    "model_path": "~/ag/model/best.pt",
    "confidence": 0.8,
    "image_size": 320,
    "detection_timeout": 60.0,

    # Arduino 1 gripper
    "gripper_ack_timeout": 3.0,
    "pick_timeout": 40.0,
    "release_timeout": 40.0,
}


STATE_RUNNING = {"PICK": 1, "RELEASE": 2}
STATE_DONE = {"PICK": 4, "RELEASE": 5}


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class PickPlaceMission(BasicNavigator):
    def __init__(self):
        super().__init__(node_name="pick_place_mission")

        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.p = {
            name: self.get_parameter(name).value
            for name in DEFAULTS
        }

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_xy = None
        self.amcl_cov = None
        self.gripper_state = None
        self.gripper_events = []

        amcl_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            depth=1,
        )
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, amcl_qos
        )
        self.create_subscription(
            String, "/gripper/status", self._status_cb, 10
        )
        self.create_subscription(
            Int32, "/gripper/state", self._state_cb, 10
        )

        self.cmd_pub = self.create_publisher(
            Twist, self.p["cmd_vel_topic"], 10
        )
        self.gripper_pub = self.create_publisher(
            String, "/gripper/command", 10
        )
        self.nomotion_cli = self.create_client(
            Empty, "/request_nomotion_update"
        )

    # ------------------------------------------------------------------
    # ROS callbacks and helpers
    # ------------------------------------------------------------------
    def _odom_cb(self, msg):
        pos = msg.pose.pose.position
        self.odom_xy = (pos.x, pos.y)

    def _amcl_cb(self, msg):
        cov = msg.pose.covariance
        self.amcl_cov = (cov[0], cov[7], cov[35])

    def _status_cb(self, msg):
        self.gripper_events.append(msg.data.strip())

    def _state_cb(self, msg):
        self.gripper_state = msg.data

    def log(self, message):
        self.get_logger().info(message)

    def spin_for(self, seconds):
        end_time = time.monotonic() + float(seconds)
        while rclpy.ok() and time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=0.05)

    def get_pose(self):
        """Return (x, y, yaw) from map -> base_footprint, or None."""
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time()
            )
        except Exception:
            return None

        trans = transform.transform.translation
        rot = transform.transform.rotation
        return (trans.x, trans.y, yaw_from_quat(rot))

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    def stop(self):
        zero = Twist()
        for _ in range(5):
            self.cmd_pub.publish(zero)
            time.sleep(0.05)

    def fail(self, message):
        self.get_logger().error(message)
        try:
            self.stop()
            self.gripper_pub.publish(String(data="abort"))
        except Exception:
            pass
        return False

    # ------------------------------------------------------------------
    # Startup / localization
    # ------------------------------------------------------------------
    def wait_ready(self):
        p = self.p
        self.log(
            f"Waiting {p['startup_delay']:.1f} s before checking Nav2..."
        )
        self.spin_for(p["startup_delay"])

        self.log("Waiting for bt_navigator to become active...")
        self._waitForNodeToActivate("bt_navigator")

        self.log("Waiting for AMCL covariance and map->base_footprint TF...")
        self.amcl_cov = None
        start = time.monotonic()
        last_update_request = 0.0

        while rclpy.ok() and time.monotonic() - start < p["localize_timeout"]:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()

            if (
                now - last_update_request > 1.5
                and self.nomotion_cli.service_is_ready()
            ):
                last_update_request = now
                self.nomotion_cli.call_async(Empty.Request())

            pose = self.get_pose()
            if self.amcl_cov is None or pose is None:
                continue

            cxx, cyy, cyaw = self.amcl_cov
            if (
                cxx < p["cov_xy_max"]
                and cyy < p["cov_xy_max"]
                and cyaw < p["cov_yaw_max"]
            ):
                self.log(
                    f"AMCL ready: cov x={cxx:.3f}, "
                    f"y={cyy:.3f}, yaw={cyaw:.3f}"
                )
                return True

        return self.fail(
            "AMCL did not converge. Check map, initial pose and TF."
        )

    # ------------------------------------------------------------------
    # Nav2 navigation
    # ------------------------------------------------------------------
    def navigate_to(self, x, y, yaw, label):
        p = self.p
        retries = int(p["goal_retries"])

        for attempt in range(1, retries + 1):
            self.log(
                f"[{label}] goal=({x:.3f}, {y:.3f}, {yaw:.3f}), "
                f"attempt {attempt}/{retries}"
            )

            # BasicNavigator.goToPose() submits the goal; it does not need
            # to be used as a Boolean return value.
            self.goToPose(self.make_pose(x, y, yaw))
            start = time.monotonic()
            timed_out = False

            while rclpy.ok() and not self.isTaskComplete():
                rclpy.spin_once(self, timeout_sec=0.05)
                if time.monotonic() - start > p["nav_timeout"]:
                    self.get_logger().error(
                        f"[{label}] Nav2 timeout; cancelling goal."
                    )
                    self.cancelTask()
                    timed_out = True
                    break

            result = TaskResult.UNKNOWN
            if not timed_out:
                result = self.getResult()

            self.spin_for(0.5)
            pose = self.get_pose()
            distance = (
                math.hypot(pose[0] - x, pose[1] - y)
                if pose is not None else None
            )

            if result == TaskResult.SUCCEEDED:
                self.log(
                    f"[{label}] Nav2 succeeded; "
                    f"distance to target={distance:.2f} m"
                    if distance is not None
                    else f"[{label}] Nav2 succeeded."
                )
                return True

            if distance is not None and distance <= p["accept_xy"]:
                self.get_logger().warn(
                    f"[{label}] Nav2 result={result}, but robot is "
                    f"{distance:.2f} m from goal; accepting position."
                )
                return True

            self.get_logger().warn(
                f"[{label}] attempt failed: result={result}, "
                f"distance={distance}"
            )
            self.spin_for(1.0)

        return self.fail(
            f"[{label}] could not reach target after {retries} attempts."
        )

    def align_yaw(self, target_yaw, label):
        p = self.p
        if not p["align_yaw"]:
            return True

        self.log(f"[{label}] aligning yaw to {target_yaw:.3f} rad")
        start = time.monotonic()
        best_error = None

        try:
            while (
                rclpy.ok()
                and time.monotonic() - start < p["align_timeout"]
            ):
                rclpy.spin_once(self, timeout_sec=0.05)
                pose = self.get_pose()
                if pose is None:
                    continue

                error = normalize_angle(target_yaw - pose[2])
                if abs(error) <= p["align_tolerance"]:
                    self.log(
                        f"[{label}] yaw aligned; error={error:+.3f} rad"
                    )
                    return True

                if best_error is None or abs(error) < best_error:
                    best_error = abs(error)
                elif abs(error) > best_error + 0.35:
                    self.get_logger().error(
                        f"[{label}] yaw error is increasing. "
                        "Check invert_turn; skipping further alignment."
                    )
                    return True

                angular = max(
                    -p["align_max_w"],
                    min(p["align_max_w"], p["align_kp"] * error),
                )
                if abs(angular) < p["align_min_w"]:
                    angular = math.copysign(p["align_min_w"], error)

                twist = Twist()
                twist.angular.z = angular
                self.cmd_pub.publish(twist)
        finally:
            self.stop()

        self.get_logger().warn(
            f"[{label}] yaw alignment timed out; continuing."
        )
        return True

    # ------------------------------------------------------------------
    # Camera + YOLO: detect box and center horizontally only
    # ------------------------------------------------------------------
    def open_camera_and_model(self):
        try:
            import cv2
            from ultralytics import YOLO
        except ImportError as exc:
            self.fail(
                f"Cannot import camera/YOLO dependency: {exc}. "
                "Check OpenCV and Ultralytics installation."
            )
            return None, None, None

        model_path = os.path.expanduser(str(self.p["model_path"]))

        if not os.path.isfile(model_path):
            self.fail(f"YOLO model file does not exist: {model_path}")
            return None, None, None

        self.log(f"Loading YOLO model: {model_path}")

        try:
            model = YOLO(model_path)
        except Exception as exc:
            self.fail(f"Cannot load YOLO model: {exc}")
            return None, None, None

        camera_index = int(self.p["camera_index"])
        width = int(self.p["camera_width"])
        height = int(self.p["camera_height"])
        fps = 30

        cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)

        if not cap.isOpened():
            cap.release()
            self.fail(f"Cannot open camera /dev/video{camera_index}")
            return None, None, None

        # Request MJPG format before setting resolution and frame rate.
        cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*"MJPG")
        )
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Read back the settings actually accepted by the camera.
        actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)

        fourcc_value = int(cap.get(cv2.CAP_PROP_FOURCC))
        actual_fourcc = "".join(
            chr((fourcc_value >> (8 * i)) & 0xFF)
            for i in range(4)
        )

        self.log(
            f"Camera configuration: {actual_width}x{actual_height}, "
            f"{actual_fps:.1f} FPS, format={actual_fourcc}"
        )

        # Check that the camera can actually deliver an image.
        self.log("Checking camera frame stream...")

        frame = None
        for attempt in range(1, 11):
            ok, frame = cap.read()

            if ok and frame is not None:
                self.log(
                    f"Camera frame received successfully "
                    f"(attempt {attempt})."
                )
                break

            self.get_logger().warning(
                f"Camera frame unavailable "
                f"(attempt {attempt}/10). Retrying..."
            )
            time.sleep(0.2)

        if frame is None:
            cap.release()
            self.fail(
                "Camera opened but failed to deliver a valid frame. "
                "Check USB connection, camera format and camera access."
            )
            return None, None, None

        self.log(f"Camera /dev/video{camera_index} is ready.")
        return cv2, model, cap

    def detect_box(self, cv2, model, frame):
        """Return best box as (center_x, confidence, area), or None."""
        result = model.predict(
            frame,
            conf=float(self.p["confidence"]),
            imgsz=int(self.p["image_size"]),
            verbose=False,
        )[0]

        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return None

        candidates = []
        for box in boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            confidence = float(box.conf[0])
            center_x = (x1 + x2) / 2.0
            area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
            candidates.append((center_x, confidence, area))

        # For a dedicated cardboard-box model, select the largest detected
        # box to avoid centering on a small secondary detection.
        return max(candidates, key=lambda item: item[2])



    def detect_and_center_box(self):
        """
        Detect cardboard box using YOLOv8.

        Behavior:
            1. Open camera and YOLO model.
            2. Keep robot stationary.
            3. Wait until a box is detected.
            4. Log BOX DETECTED.
            5. Close camera and return success.

        No horizontal centering.
        No robot rotation.
        """

        cv2, model, cap = self.open_camera_and_model()

        if cap is None:
            return False

        p = self.p
        start_time = time.monotonic()

        self.log(
            "Waiting for cardboard box detection at POS1. "
            "Robot remains stationary."
        )

        try:
            while rclpy.ok():

                rclpy.spin_once(self, timeout_sec=0.001)

                ok, frame = cap.read()

                if not ok:
                    self.log("WARNING: Camera frame unavailable. Retrying...")

                    retry_count = 0

                    while not ok and retry_count < 10 and rclpy.ok():
                        retry_count += 1

                        rclpy.spin_once(self, timeout_sec=0.01)
                        time.sleep(0.1)

                        ok, frame = cap.read()

                    if not ok:
                        self.fail(
                            "Camera failed to provide frames after 10 retries."
                        )
                        return False

                detection = self.detect_box(cv2, model, frame)

                if detection is not None:

                    center_x, confidence, area = detection

                    self.log("========================================")
                    self.log("BOX DETECTED")
                    self.log(f"Confidence: {confidence:.2f}")
                    self.log(f"Bounding box center X: {center_x:.1f}")
                    self.log(f"Bounding box area: {area:.0f}")
                    self.log("Robot will start straight approach.")
                    self.log("========================================")

                    return True

                if time.monotonic() - start_time > p["detection_timeout"]:

                    self.fail(
                        "BOX detection timeout. "
                        "No cardboard box detected."
                    )
                    return False

        finally:
            self.stop()
            cap.release()
            cv2.destroyAllWindows()

        return False



    # ------------------------------------------------------------------
    # Fixed-distance straight approach, measured using /odom
    # ------------------------------------------------------------------
    def drive_forward(self, distance):
        p = self.p
        distance = float(distance)
        if distance <= 0.0:
            return self.fail("forward_distance must be greater than zero.")

        self.log(
            f"Driving straight {distance:.2f} m at "
            f"{p['drive_speed']:.2f} m/s. Camera is not used for ranging."
        )

        self.odom_xy = None
        start_wait = time.monotonic()
        while rclpy.ok() and self.odom_xy is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - start_wait > 5.0:
                return self.fail("No /odom received; cannot approach box.")

        start_x, start_y = self.odom_xy
        twist = Twist()
        twist.linear.x = float(p["drive_speed"])
        start_time = time.monotonic()
        travelled = 0.0
        success = False
        failure_reason = "Forward approach failed."

        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)

                if self.odom_xy is not None:
                    travelled = math.hypot(
                        self.odom_xy[0] - start_x,
                        self.odom_xy[1] - start_y,
                    )

                if travelled >= distance:
                    success = True
                    break

                elapsed = time.monotonic() - start_time
                if elapsed > p["drive_timeout"]:
                    failure_reason = (
                        f"Approach timeout: travelled {travelled:.3f} "
                        f"of {distance:.3f} m."
                    )
                    break

                if elapsed > 3.0 and travelled < 0.03:
                    failure_reason = (
                        "Robot is not moving. Check motor control, odometry "
                        "and min_linear in navigation_real.launch.py."
                    )
                    break

                self.cmd_pub.publish(twist)
        finally:
            self.stop()

        self.log(f"Straight approach finished: {travelled:.3f} m")
        if not success:
            return self.fail(failure_reason)

        self.spin_for(0.5)
        return True

    # ------------------------------------------------------------------
    # Arduino 1 gripper protocol
    # ------------------------------------------------------------------
    def run_gripper(self, command, name, timeout):
        self.gripper_events.clear()
        self.log(f"Sending {name} command to Arduino 1.")

        acknowledged = False
        attempts = 0
        last_send = 0.0
        start_time = time.monotonic()

        while rclpy.ok():
            now = time.monotonic()

            if (
                not acknowledged
                and now - last_send >= self.p["gripper_ack_timeout"]
            ):
                if attempts >= 3:
                    return self.fail(
                        f"{name}: no acknowledgement from Arduino 1."
                    )
                self.gripper_pub.publish(String(data=command))
                attempts += 1
                last_send = now

            rclpy.spin_once(self, timeout_sec=0.05)

            while self.gripper_events:
                event = self.gripper_events.pop(0)
                if event == f"{name}_START":
                    acknowledged = True
                elif event == f"{name}_DONE":
                    self.log(f"{name} completed.")
                    return True
                elif event == "BLOCKED":
                    return self.fail(
                        f"{name}: Arduino 1 reports motors disabled (E 0)."
                    )
                elif (
                    event == "BUSY"
                    and self.gripper_state != STATE_RUNNING[name]
                ):
                    return self.fail(
                        f"{name}: Arduino 1 is busy with another task."
                    )
                elif event == "ABORTED":
                    return self.fail(f"{name}: aborted by Arduino 1.")

            if self.gripper_state == STATE_RUNNING[name]:
                acknowledged = True
            elif (
                acknowledged
                and self.gripper_state == STATE_DONE[name]
            ):
                self.log(f"{name} completed (state feedback).")
                return True

            if now - start_time > timeout:
                return self.fail(
                    f"{name}: timed out after {timeout:.0f} seconds."
                )

        return False

    # ------------------------------------------------------------------
    # Mission sequence
    # ------------------------------------------------------------------
    def run(self):
        p = self.p
        self.log("========== PICK AND PLACE MISSION START ==========")

        if not self.wait_ready():
            return False

        # 1. Navigate to the first station.
        if not self.navigate_to(
            p["pos1_x"], p["pos1_y"], p["pos1_yaw"], "POS1"
        ):
            return False

        self.spin_for(p["settle_time"])
        if not self.align_yaw(p["pos1_yaw"], "POS1"):
            return False

        # 2. Only now start camera recognition and horizontal centering.
        if not self.detect_and_center_box():
            return False

        # 3. Camera is closed. Drive straight by fixed odometry distance.
        if not self.drive_forward(p["forward_distance"]):
            return False

        # 4. Pick the box.
        if not self.run_gripper("pick", "PICK", p["pick_timeout"]):
            return False

        # 5. Navigate to the delivery station.
        if not self.navigate_to(
            p["pos2_x"], p["pos2_y"], p["pos2_yaw"], "POS2"
        ):
            return False

        self.spin_for(p["settle_time"])
        if not self.align_yaw(p["pos2_yaw"], "POS2"):
            return False

        # 6. Release the box.
        if not self.run_gripper(
            "release", "RELEASE", p["release_timeout"]
        ):
            return False

        self.log("========== MISSION COMPLETE ==========")
        return True


def main():
    rclpy.init()
    mission = PickPlaceMission()
    success = False

    try:
        success = mission.run()
    except KeyboardInterrupt:
        mission.get_logger().warning("Mission interrupted by user.")
    except Exception as exc:
        mission.get_logger().exception(f"Unhandled mission error: {exc}")
    finally:
        try:
            mission.stop()
        except Exception:
            pass

        mission.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()