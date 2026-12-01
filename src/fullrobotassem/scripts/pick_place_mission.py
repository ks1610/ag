#!/usr/bin/env python3
"""
pick_place_mission.py  (real robot)

START -> position 1 -> forward 0.5 m -> PICK (Arduino 1) -> position 2
      -> RELEASE (Arduino 1) -> COMPLETE

Needs: Nav2 localization running (navigation_real.launch.py) and the patched
serial_bridge, which provides /gripper/command, /gripper/status, /gripper/state.

Notes
- BasicNavigator.waitUntilNav2Active() is NOT used: for AMCL it publishes a
  default initial pose, which would overwrite the global localization that
  navigation_real.launch.py starts. We wait for bt_navigator instead and then
  check the AMCL covariance ourselves.
- A Nav2 goal that ends "aborted" is accepted when the robot is already within
  accept_xy of the target (Nav2 sometimes aborts after arriving).
"""
import math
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
    # Position 1 (from /amcl_pose)
    'pos1_x': 0.1529,
    'pos1_y': -0.4181,
    'pos1_yaw': -0.1788,
    # Position 2 (from /amcl_pose)
    'pos2_x': -0.3700,
    'pos2_y': -1.2189,
    'pos2_yaw': 0.0146,

    # Straight drive after reaching position 1 (distance from /odom)
    'forward_distance': 0.5,
    'drive_speed': 0.08,
    'drive_timeout': 20.0,
    'cmd_vel_topic': '/cmd_vel_smoothed',   # same input the launch file's spin uses

    # Start-up / localization
    'startup_delay': 20.0,        # Nav2 start (3 s) + global localization spin (~16 s)
    'localize_timeout': 60.0,
    'cov_xy_max': 0.10,
    'cov_yaw_max': 0.10,

    # Nav2 goals
    'goal_retries': 3,
    'nav_timeout': 120.0,
    'accept_xy': 0.25,
    'settle_time': 1.0,

    # Final in-place alignment to the goal yaw (Nav2 yaw tolerance is 0.5 rad)
    'align_yaw': True,
    'align_tolerance': 0.08,
    'align_max_w': 0.4,
    'align_min_w': 0.2,
    'align_kp': 1.0,
    'align_timeout': 15.0,

    # Gripper (Arduino 1)
    'gripper_ack_timeout': 3.0,
    'pick_timeout': 40.0,
    'release_timeout': 40.0,
}

# /gripper/state codes sent by arduino1_master.ino
STATE_RUNNING = {'PICK': 1, 'RELEASE': 2}
STATE_DONE = {'PICK': 4, 'RELEASE': 5}


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PickPlaceMission(BasicNavigator):

    def __init__(self):
        super().__init__(node_name='pick_place_mission')

        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in DEFAULTS}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_xy = None
        self.amcl_cov = None
        self.gripper_state = None
        self.gripper_events = []

        amcl_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            depth=1)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, amcl_qos)
        self.create_subscription(String, '/gripper/status', self._status_cb, 10)
        self.create_subscription(Int32, '/gripper/state', self._state_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.gripper_pub = self.create_publisher(String, '/gripper/command', 10)
        self.nomotion_cli = self.create_client(Empty, '/request_nomotion_update')

    # ------------------------------------------------------------------
    # Callbacks and small helpers
    # ------------------------------------------------------------------
    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        self.odom_xy = (p.x, p.y)

    def _amcl_cb(self, msg):
        c = msg.pose.covariance
        self.amcl_cov = (c[0], c[7], c[35])

    def _status_cb(self, msg):
        self.gripper_events.append(msg.data.strip())

    def _state_cb(self, msg):
        self.gripper_state = msg.data

    def log(self, text):
        self.get_logger().info(text)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def get_pose(self):
        """Robot pose in the map frame: (x, y, yaw) or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        return (t.transform.translation.x,
                t.transform.translation.y,
                yaw_from_quat(t.transform.rotation))

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def stop(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def fail(self, text):
        self.get_logger().error(text)
        try:
            self.stop()
            self.gripper_pub.publish(String(data='abort'))
        except Exception:
            pass
        return False

    # ------------------------------------------------------------------
    # Start-up
    # ------------------------------------------------------------------
    def wait_ready(self):
        p = self.p
        self.log(f"Waiting {p['startup_delay']:.0f} s for Nav2 start-up and "
                 'global localization...')
        self.spin_for(p['startup_delay'])

        self.log('Waiting for bt_navigator to become active...')
        self._waitForNodeToActivate('bt_navigator')

        self.log('Waiting for AMCL to converge...')
        self.amcl_cov = None            # ignore anything received so far
        t0 = time.monotonic()
        last_nudge = 0.0
        while rclpy.ok() and time.monotonic() - t0 < p['localize_timeout']:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - last_nudge > 1.5:   # force a fresh AMCL update while standing still
                last_nudge = now
                if self.nomotion_cli.service_is_ready():
                    self.nomotion_cli.call_async(Empty.Request())
            if self.amcl_cov is None or self.get_pose() is None:
                continue
            cxx, cyy, cyaw = self.amcl_cov
            if (cxx < p['cov_xy_max'] and cyy < p['cov_xy_max']
                    and cyaw < p['cov_yaw_max']):
                self.log(f'Localized (cov x={cxx:.3f} y={cyy:.3f} yaw={cyaw:.3f})')
                return True
        return self.fail('AMCL did not converge. Check the map and the robot start pose.')

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------
    def navigate_to(self, x, y, yaw, label):
        p = self.p
        retries = int(p['goal_retries'])
        for attempt in range(1, retries + 1):
            self.log(f'[{label}] goal ({x:.3f}, {y:.3f}, {yaw:.3f}) '
                     f'attempt {attempt}/{retries}')
            result = TaskResult.UNKNOWN
            if self.goToPose(self.make_pose(x, y, yaw)):
                t0 = time.monotonic()
                timed_out = False
                while not self.isTaskComplete():
                    if time.monotonic() - t0 > p['nav_timeout']:
                        self.get_logger().warn(f'[{label}] Nav2 timeout, cancelling')
                        self.cancelTask()
                        timed_out = True
                        break
                if not timed_out:
                    result = self.getResult()
            self.spin_for(0.5)

            pose = self.get_pose()
            dist = math.hypot(pose[0] - x, pose[1] - y) if pose else None

            if result == TaskResult.SUCCEEDED:
                self.log(f'[{label}] reached (Nav2 SUCCEEDED, {dist:.2f} m from target)'
                         if dist is not None else f'[{label}] reached')
                return True
            if dist is not None and dist <= p['accept_xy']:
                self.get_logger().warn(
                    f'[{label}] Nav2 returned {result} but the robot is '
                    f'{dist:.2f} m from the target: accepting')
                return True
            self.get_logger().warn(
                f'[{label}] attempt {attempt} failed ({result}, '
                f'dist={dist if dist is None else round(dist, 2)})')
            self.spin_for(1.0)
        return self.fail(f'[{label}] could not reach the goal after {retries} attempts')

    def align_yaw(self, target_yaw, label):
        p = self.p
        if not p['align_yaw']:
            return True
        self.log(f'[{label}] aligning to yaw {target_yaw:.3f} rad')
        twist = Twist()
        t0 = time.monotonic()
        best = None
        try:
            while rclpy.ok() and time.monotonic() - t0 < p['align_timeout']:
                rclpy.spin_once(self, timeout_sec=0.05)
                pose = self.get_pose()
                if pose is None:
                    continue
                err = normalize_angle(target_yaw - pose[2])
                if abs(err) <= p['align_tolerance']:
                    self.log(f'[{label}] aligned (error {err:+.3f} rad)')
                    return True
                if best is None or abs(err) < best:
                    best = abs(err)
                elif abs(err) > best + 0.35:
                    self.get_logger().error(
                        f'[{label}] yaw error is growing: turn direction may be '
                        'inverted (check invert_turn). Skipping alignment.')
                    return True
                w = max(-p['align_max_w'], min(p['align_max_w'], p['align_kp'] * err))
                if abs(w) < p['align_min_w']:
                    w = math.copysign(p['align_min_w'], err)
                twist.angular.z = w
                self.cmd_pub.publish(twist)
        finally:
            self.stop()
        self.get_logger().warn(f'[{label}] alignment timed out, continuing')
        return True

    def drive_forward(self, distance):
        p = self.p
        self.log(f'Driving forward {distance:.2f} m at {p["drive_speed"]:.2f} m/s')

        self.odom_xy = None
        t0 = time.monotonic()
        while self.odom_xy is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > 5.0:
                return self.fail('No /odom received, cannot drive forward.')
        sx, sy = self.odom_xy

        twist = Twist()
        twist.linear.x = float(p['drive_speed'])
        traveled = 0.0
        t_start = time.monotonic()
        ok = False
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.odom_xy is not None:
                    traveled = math.hypot(self.odom_xy[0] - sx, self.odom_xy[1] - sy)
                if traveled >= distance:
                    ok = True
                    break
                elapsed = time.monotonic() - t_start
                if elapsed > p['drive_timeout']:
                    self.get_logger().error(
                        f'Drive timeout: {traveled:.3f} of {distance:.3f} m')
                    break
                if elapsed > 3.0 and traveled < 0.03:
                    self.get_logger().error(
                        'Robot is not moving. Check the wheels, odometry and '
                        'min_linear in the launch file.')
                    break
                self.cmd_pub.publish(twist)
        finally:
            self.stop()

        self.log(f'Drive finished: traveled {traveled:.3f} m')
        self.spin_for(0.5)
        return ok or self.fail('Forward drive failed.')

    # ------------------------------------------------------------------
    # Gripper (Arduino 1)
    # ------------------------------------------------------------------
    def run_gripper(self, command, name, timeout):
        """Send 'pick' / 'release' and wait for NAME_DONE."""
        p = self.p
        self.gripper_events.clear()
        self.log(f'Sending {name} request to Arduino 1')

        acked = False
        attempts = 0
        last_send = 0.0
        t_start = time.monotonic()

        while rclpy.ok():
            now = time.monotonic()
            if not acked and now - last_send >= p['gripper_ack_timeout']:
                if attempts >= 3:
                    return self.fail(f'{name}: no response from Arduino 1.')
                self.gripper_pub.publish(String(data=command))
                attempts += 1
                last_send = now

            rclpy.spin_once(self, timeout_sec=0.05)

            while self.gripper_events:
                event = self.gripper_events.pop(0)
                if event == f'{name}_START':
                    acked = True
                elif event == f'{name}_DONE':
                    self.log(f'{name} done')
                    return True
                elif event == 'BLOCKED':
                    return self.fail(f'{name}: Arduino 1 motors are disabled (E 0).')
                elif event == 'BUSY' and self.gripper_state != STATE_RUNNING[name]:
                    return self.fail(f'{name}: Arduino 1 is busy with another task.')
                elif event == 'ABORTED':
                    return self.fail(f'{name}: aborted by Arduino 1.')

            if self.gripper_state == STATE_RUNNING[name]:
                acked = True
            elif acked and self.gripper_state == STATE_DONE[name]:
                self.log(f'{name} done (state)')
                return True

            if now - t_start > timeout:
                return self.fail(f'{name}: timeout after {timeout:.0f} s.')
        return False

    # ------------------------------------------------------------------
    # Mission
    # ------------------------------------------------------------------
    def run(self):
        p = self.p
        self.log('=== MISSION START ===')

        if not self.wait_ready():
            return False

        # 1. Position 1
        if not self.navigate_to(p['pos1_x'], p['pos1_y'], p['pos1_yaw'], 'POS1'):
            return False
        self.spin_for(p['settle_time'])
        self.align_yaw(p['pos1_yaw'], 'POS1')

        # 2. Forward 0.5 m
        if not self.drive_forward(p['forward_distance']):
            return False

        # 3. Pick
        if not self.run_gripper('pick', 'PICK', p['pick_timeout']):
            return False

        # 4. Position 2
        if not self.navigate_to(p['pos2_x'], p['pos2_y'], p['pos2_yaw'], 'POS2'):
            return False
        self.spin_for(p['settle_time'])
        self.align_yaw(p['pos2_yaw'], 'POS2')

        # 5. Release
        if not self.run_gripper('release', 'RELEASE', p['release_timeout']):
            return False

        self.log('=== MISSION COMPLETE ===')
        return True


def main():
    rclpy.init()
    mission = PickPlaceMission()
    success = False
    try:
        success = mission.run()
    except KeyboardInterrupt:
        mission.get_logger().warn('Interrupted by user')
    finally:
        try:
            mission.stop()
        except Exception:
            pass
        mission.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()