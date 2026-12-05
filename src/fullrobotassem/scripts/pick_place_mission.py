#!/usr/bin/env python3
import math
import time
import os
from collections import deque

import cv2
import rclpy

from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

from tf2_ros import Buffer, TransformListener

from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)

from ultralytics import YOLO


# ============================================================
# DEFAULT PARAMETERS
# ============================================================

DEFAULTS = {
    # POS1
    "pos1_x": 0.6709364410240704,
    "pos1_y": 0.16820805810837744,
    "pos1_yaw": 1.3291767912741348,

    # POS2
    "pos2_x": -0.11833981912451137,
    "pos2_y": -1.5197617176364373,
    "pos2_yaw": -1.9633761071565952,

    # YOLO
    "model_path": "~/ag/model/best.pt",
    "confidence": 0.8,
    "camera_index": 0,
    "camera_width": 640,
    "camera_height": 480,
    "image_size": 320,
    "detection_timeout": 60.0,

    # LiDAR approach
    "target_distance": 0.23,
    "approach_speed": 0.04,
    "approach_timeout": 30.0,
    "lidar_timeout": 2.0,
    "lidar_front_half_angle_deg": 15.0,

    # Robot control
    "cmd_vel_topic": "/cmd_vel_smoothed",
    "align_yaw": True,
    "yaw_tolerance": 0.05,
    "yaw_kp": 1.0,
    "max_angular_speed": 0.25,
    "yaw_timeout": 25.0,

    # Timing
    "startup_delay": 0.0,
    "settle_time": 1.0,

    # Gripper
    "gripper_command_topic": "/gripper/command",
    "gripper_status_topic": "/gripper/status",
    "gripper_timeout": 40.0,
    "gripper_retry_interval": 3.0,
    "gripper_max_retries": 3,
}


# ============================================================
# ANGLE HELPERS
# ============================================================

def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q):
    sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
    cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

    return math.atan2(sin_yaw, cos_yaw)


# ============================================================
# MAIN MISSION
# ============================================================

class PickPlaceMission(BasicNavigator):

    def __init__(self):
        super().__init__()

        self.get_logger().info("Initializing Pick and Place Mission")

        # ----------------------------------------------------
        # Parameters
        # ----------------------------------------------------

        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)

        self.p = {
            name: self.get_parameter(name).value
            for name in DEFAULTS
        }

        self.p["model_path"] = os.path.expanduser(
            self.p["model_path"]
        )

        # ----------------------------------------------------
        # ROS publishers
        # ----------------------------------------------------

        self.cmd_vel_pub = self.create_publisher(
            Twist,
            self.p["cmd_vel_topic"],
            10,
        )

        self.gripper_command_pub = self.create_publisher(
            String,
            self.p["gripper_command_topic"],
            10,
        )

        # ----------------------------------------------------
        # QoS PROFILE FOR AMCL
        # ----------------------------------------------------

        self.amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # ----------------------------------------------------
        # ROS subscribers
        # ----------------------------------------------------

        self.create_subscription(
            LaserScan,
            "/scan",
            self._scan_cb,
            10,
        )

        self.create_subscription(
            Odometry,
            "/odom",
            self._odom_cb,
            10,
        )

        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._amcl_cb,
            self.amcl_qos,
        )

        self.create_subscription(
            String,
            self.p["gripper_status_topic"],
            self._status_cb,
            10,
        )

        # ----------------------------------------------------
        # TF
        # ----------------------------------------------------

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )

        # ----------------------------------------------------
        # Runtime variables
        # ----------------------------------------------------

        self.latest_scan = None
        self.latest_scan_time = None

        self.odom_xy = None

        self.amcl_pose = None
        self.amcl_yaw = None
        self.amcl_time = None

        self.gripper_events = deque(maxlen=100)

        self.get_logger().info(
            "Pick and Place Mission initialized"
        )

    # ========================================================
    # ROS CALLBACKS
    # ========================================================

    def _scan_cb(self, msg):
        self.latest_scan = msg
        self.latest_scan_time = time.monotonic()

    def _odom_cb(self, msg):
        pos = msg.pose.pose.position

        self.odom_xy = (
            pos.x,
            pos.y,
        )

    def _amcl_cb(self, msg):
        pose = msg.pose.pose

        self.amcl_pose = pose

        self.amcl_yaw = yaw_from_quat(
            pose.orientation
        )

        self.amcl_time = time.monotonic()

        self.get_logger().info(
            "AMCL received: "
            f"x={pose.position.x:.3f}, "
            f"y={pose.position.y:.3f}, "
            f"yaw={self.amcl_yaw:.3f} rad"
        )

        self.amcl_time = time.monotonic()

    def _status_cb(self, msg):
        status = msg.data.strip()

        self.gripper_events.append(status)

        self.get_logger().info(
            f"Gripper status: {status}"
        )

    # ========================================================
    # BASIC HELPERS
    # ========================================================

    def spin_for(self, duration):
        end_time = time.monotonic() + duration

        while rclpy.ok() and time.monotonic() < end_time:
            rclpy.spin_once(
                self,
                timeout_sec=0.05,
            )

    def stop(self):
        msg = Twist()

        for _ in range(5):
            self.cmd_vel_pub.publish(msg)
            self.spin_for(0.05)

    def wait_for_amcl(self, timeout=30.0):
        self.get_logger().info(
            "Waiting for AMCL pose..."
        )

        start = time.monotonic()

        while rclpy.ok():
            rclpy.spin_once(
                self,
                timeout_sec=0.1,
            )

            if (
                self.amcl_pose is not None
                and self.amcl_time is not None
                and time.monotonic() - self.amcl_time < 2.0
            ):
                self.get_logger().info(
                    "AMCL pose received"
                )
                return True

            if time.monotonic() - start > timeout:
                self.get_logger().error(
                    "Timeout waiting for AMCL pose"
                )
                return False

        return False

    # ========================================================
    # NAVIGATION
    # ========================================================

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()

        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0

        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    def navigate_to(self, x, y, yaw, name):
        self.get_logger().info(
            f"Navigating to {name}"
        )

        goal = self.make_pose(
            x,
            y,
            yaw,
        )

        self.goToPose(goal)

        while rclpy.ok() and not self.isTaskComplete():
            feedback = self.getFeedback()

            if feedback is not None:
                pass

            rclpy.spin_once(
                self,
                timeout_sec=0.05,
            )

        result = self.getResult()

        if result == TaskResult.SUCCEEDED:
            self.get_logger().info(
                f"Navigation to {name} succeeded"
            )
            return True

        if result == TaskResult.CANCELED:
            self.get_logger().error(
                f"Navigation to {name} canceled"
            )
        else:
            self.get_logger().error(
                f"Navigation to {name} failed"
            )

        self.stop()
        return False

    # ========================================================
    # YAW ALIGNMENT
    # ========================================================

    def align_yaw(self, target_yaw, name):
        if not self.p["align_yaw"]:
            return True

        self.get_logger().info(
            f"Aligning yaw at {name}"
        )

        start = time.monotonic()

        try:
            while rclpy.ok():
                rclpy.spin_once(
                    self,
                    timeout_sec=0.05,
                )

                if (
                    self.amcl_yaw is None
                    or self.amcl_time is None
                    or time.monotonic() - self.amcl_time > 2.0
                ):
                    self.get_logger().warning(
                        "AMCL data is unavailable during yaw alignment"
                    )
                    self.spin_for(0.1)
                    continue

                error = normalize_angle(
                    target_yaw - self.amcl_yaw
                )

                if abs(error) <= self.p["yaw_tolerance"]:
                    self.get_logger().info(
                        f"{name}: yaw alignment completed"
                    )
                    return True

                angular = (
                    self.p["yaw_kp"] * error
                )

                angular = max(
                    -self.p["max_angular_speed"],
                    min(
                        self.p["max_angular_speed"],
                        angular,
                    ),
                )

                cmd = Twist()
                cmd.angular.z = angular

                self.cmd_vel_pub.publish(cmd)

                if time.monotonic() - start > self.p["yaw_timeout"]:
                    self.get_logger().error(
                        f"{name}: yaw alignment timeout"
                    )
                    return False

        finally:
            self.stop()

        return False

    # ========================================================
    # YOLO OBJECT DETECTION
    # ========================================================

    def detect_box(self):
        self.get_logger().info(
            "Starting camera and YOLO detection"
        )

        model_path = self.p["model_path"]

        if not os.path.isfile(model_path):
            self.get_logger().error(
                f"YOLO model not found: {model_path}"
            )
            return False

        try:
            model = YOLO(model_path)
        except Exception as exc:
            self.get_logger().error(
                f"Cannot load YOLO model: {exc}"
            )
            return False

        camera_index = int(self.p["camera_index"])

        cap = cv2.VideoCapture(
            camera_index,
            cv2.CAP_V4L2,
        )

        cap.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            int(self.p["camera_width"]),
        )

        cap.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            int(self.p["camera_height"]),
        )

        cap.set(
            cv2.CAP_PROP_FPS,
            30,
        )

        if not cap.isOpened():
            self.get_logger().error(
                f"Cannot open camera index {camera_index}"
            )
            cap.release()
            return False

        self.get_logger().info(
            "Camera opened. Detecting cardboard box..."
        )

        start = time.monotonic()
        detected = False

        try:
            while rclpy.ok():
                rclpy.spin_once(
                    self,
                    timeout_sec=0.01,
                )

                ret, frame = cap.read()

                if not ret or frame is None:
                    self.get_logger().warning(
                        "Camera frame read failed"
                    )

                    if (
                        time.monotonic() - start
                        > self.p["detection_timeout"]
                    ):
                        break

                    self.spin_for(0.1)
                    continue

                results = model.predict(
                    source=frame,
                    imgsz=int(self.p["image_size"]),
                    conf=float(self.p["confidence"]),
                    verbose=False,
                )

                for result in results:
                    if (
                        result.boxes is not None
                        and len(result.boxes) > 0
                    ):
                        detected = True
                        break

                if detected:
                    self.get_logger().info(
                        "================================"
                    )
                    self.get_logger().info(
                        "BOX DETECTED"
                    )
                    self.get_logger().info(
                        "================================"
                    )
                    break

                if (
                    time.monotonic() - start
                    > self.p["detection_timeout"]
                ):
                    self.get_logger().error(
                        "YOLO detection timeout"
                    )
                    break

        except Exception as exc:
            self.get_logger().error(
                f"YOLO detection error: {exc}"
            )
            detected = False

        finally:
            cap.release()

        cv2.destroyAllWindows()

        if detected:
            self.get_logger().info(
                "Box detection completed"
            )
        else:
            self.get_logger().error(
                "No box detected"
            )

        return detected

    # ========================================================
    # LIDAR FRONT DISTANCE
    # ========================================================

    def get_front_lidar_distance(self):
        scan = self.latest_scan

        if (
            scan is None
            or self.latest_scan_time is None
        ):
            return None

        if (
            time.monotonic() - self.latest_scan_time
            > self.p["lidar_timeout"]
        ):
            return None

        try:
            transform = self.tf_buffer.lookup_transform(
                scan.header.frame_id,
                "base_footprint",
                Time(),
            )

        except Exception as exc:
            self.get_logger().warning(
                f"Cannot get LiDAR TF: {exc}"
            )
            return None

        # Forward direction of base_footprint
        # expressed in the LiDAR scan frame.
        front_angle = yaw_from_quat(
            transform.transform.rotation
        )

        half_angle = math.radians(
            self.p["lidar_front_half_angle_deg"]
        )

        valid_ranges = []

        for i, distance in enumerate(scan.ranges):
            angle = (
                scan.angle_min
                + i * scan.angle_increment
            )

            angle_error = normalize_angle(
                angle - front_angle
            )

            if abs(angle_error) > half_angle:
                continue

            if not math.isfinite(distance):
                continue

            if not (
                scan.range_min
                <= distance
                <= scan.range_max
            ):
                continue

            valid_ranges.append(distance)

        if not valid_ranges:
            return None

        return min(valid_ranges)

    # ========================================================
    # APPROACH BOX USING LIDAR
    # ========================================================

    def drive_until_lidar_distance(self):
        target = float(
            self.p["target_distance"]
        )

        speed = float(
            self.p["approach_speed"]
        )

        timeout = float(
            self.p["approach_timeout"]
        )

        self.get_logger().info(
            "Starting LiDAR-based approach"
        )

        self.get_logger().info(
            f"Target front distance: {target:.3f} m"
        )

        start = time.monotonic()

        # Wait for a fresh scan before moving.
        while rclpy.ok():
            rclpy.spin_once(
                self,
                timeout_sec=0.05,
            )

            distance = self.get_front_lidar_distance()

            if distance is not None:
                break

            if time.monotonic() - start > self.p["lidar_timeout"] + 2.0:
                self.get_logger().error(
                    "No valid front LiDAR measurement"
                )
                self.stop()
                return False

        try:
            while rclpy.ok():
                rclpy.spin_once(
                    self,
                    timeout_sec=0.02,
                )

                distance = self.get_front_lidar_distance()

                if distance is None:
                    self.get_logger().error(
                        "LiDAR data lost or invalid. Stopping robot."
                    )
                    return False

                self.get_logger().info(
                    f"Front distance: {distance:.3f} m"
                )

                if distance <= target:
                    self.get_logger().info(
                        "Target LiDAR distance reached"
                    )
                    return True

                if time.monotonic() - start > timeout:
                    self.get_logger().error(
                        "LiDAR approach timeout"
                    )
                    return False

                cmd = Twist()
                cmd.linear.x = speed

                self.cmd_vel_pub.publish(cmd)

        finally:
            self.stop()

        return False

    # ========================================================
    # ARDUINO GRIPPER COMMAND
    # ========================================================

    def send_gripper_command(self, command):
        command = command.lower()

        if command == "pick":
            start_status = "PICK_START"
            done_status = "PICK_DONE"

        elif command == "release":
            start_status = "RELEASE_START"
            done_status = "RELEASE_DONE"

        else:
            self.get_logger().error(
                f"Unknown gripper command: {command}"
            )
            return False

        self.get_logger().info(
            f"Sending gripper command: {command}"
        )

        for attempt in range(
            1,
            int(self.p["gripper_max_retries"]) + 1,
        ):
            # Remove old events before sending a new command.
            self.gripper_events.clear()

            msg = String()
            msg.data = command

            self.gripper_command_pub.publish(msg)

            self.get_logger().info(
                f"Published '{command}' "
                f"(attempt {attempt})"
            )

            start = time.monotonic()
            acknowledged = False

            while rclpy.ok():
                rclpy.spin_once(
                    self,
                    timeout_sec=0.05,
                )

                events = list(self.gripper_events)

                if "BLOCKED" in events:
                    self.get_logger().error(
                        "Gripper reports BLOCKED"
                    )
                    return False

                if "ABORTED" in events:
                    self.get_logger().error(
                        "Gripper reports ABORTED"
                    )
                    return False

                if "BUSY" in events:
                    self.get_logger().warning(
                        "Gripper is BUSY"
                    )
                    return False

                if done_status in events:
                    self.get_logger().info(
                        f"{command.upper()} completed"
                    )
                    return True

                if start_status in events:
                    acknowledged = True

                elapsed = time.monotonic() - start

                if acknowledged:
                    if elapsed > self.p["gripper_timeout"]:
                        self.get_logger().error(
                            f"{command.upper()} execution timeout"
                        )
                        return False

                else:
                    if elapsed >= self.p["gripper_retry_interval"]:
                        break

            self.get_logger().warning(
                f"No {start_status} received"
            )

        self.get_logger().error(
            f"Failed to execute {command.upper()}"
        )

        return False

    # ========================================================
    # COMPLETE MISSION
    # ========================================================

    def run(self):
        self.get_logger().info(
            "========================================"
        )
        self.get_logger().info(
            "START AUTONOMOUS PICK AND PLACE MISSION"
        )
        self.get_logger().info(
            "========================================"
        )

        if self.p["startup_delay"] > 0.0:
            self.spin_for(
                self.p["startup_delay"]
            )

        # ----------------------------------------------------
        # Step 1: Wait for AMCL
        # ----------------------------------------------------

        if not self.wait_for_amcl():
            return False

        # ----------------------------------------------------
        # Step 2: Wait for Nav2
        # ----------------------------------------------------

        self.get_logger().info(
            "Waiting for Nav2 to become active..."
        )

        self.waitUntilNav2Active()

        # ----------------------------------------------------
        # Step 3: Navigate to POS1
        # ----------------------------------------------------

        if not self.navigate_to(
            self.p["pos1_x"],
            self.p["pos1_y"],
            self.p["pos1_yaw"],
            "POS1",
        ):
            return False

        self.spin_for(
            self.p["settle_time"]
        )

        if not self.align_yaw(
            self.p["pos1_yaw"],
            "POS1",
        ):
            return False

        self.spin_for(
            self.p["settle_time"]
        )

        # ----------------------------------------------------
        # Step 4: Detect box
        # ----------------------------------------------------

        if not self.detect_box():
            self.get_logger().error(
                "Mission stopped: box not detected"
            )
            return False

        # ----------------------------------------------------
        # Step 5: Approach using LiDAR
        # ----------------------------------------------------

        if not self.drive_until_lidar_distance():
            self.get_logger().error(
                "Mission stopped: LiDAR approach failed"
            )
            return False

        # ----------------------------------------------------
        # Step 6: PICK
        # ----------------------------------------------------

        if not self.send_gripper_command("pick"):
            self.get_logger().error(
                "Mission stopped: PICK failed"
            )
            return False

        self.spin_for(
            self.p["settle_time"]
        )

        # ----------------------------------------------------
        # Step 7: Navigate to POS2
        # ----------------------------------------------------

        if not self.navigate_to(
            self.p["pos2_x"],
            self.p["pos2_y"],
            self.p["pos2_yaw"],
            "POS2",
        ):
            return False

        self.spin_for(
            self.p["settle_time"]
        )

        if not self.align_yaw(
            self.p["pos2_yaw"],
            "POS2",
        ):
            return False

        self.spin_for(
            self.p["settle_time"]
        )

        # ----------------------------------------------------
        # Step 8: RELEASE
        # ----------------------------------------------------

        if not self.send_gripper_command("release"):
            self.get_logger().error(
                "Mission stopped: RELEASE failed"
            )
            return False

        # ----------------------------------------------------
        # Mission completed
        # ----------------------------------------------------

        self.stop()

        self.get_logger().info(
            "========================================"
        )
        self.get_logger().info(
            "PICK AND PLACE MISSION COMPLETED"
        )
        self.get_logger().info(
            "========================================"
        )

        return True


# ============================================================
# MAIN
# ============================================================

def main(args=None):
    rclpy.init(args=args)

    navigator = None

    try:
        navigator = PickPlaceMission()

        success = navigator.run()

        if success:
            navigator.get_logger().info(
                "Mission finished successfully"
            )
        else:
            navigator.get_logger().error(
                "Mission terminated with an error"
            )

    except KeyboardInterrupt:
        if navigator is not None:
            navigator.get_logger().warning(
                "Mission interrupted by user"
            )

    except Exception as exc:
        if navigator is not None:
            navigator.get_logger().error(
                f"Unexpected error: {exc}"
            )
        else:
            print(f"Unexpected error: {exc}")

    finally:
        if navigator is not None:
            navigator.stop()
            navigator.destroyNode()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
