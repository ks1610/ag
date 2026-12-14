
import math
import re
import time

import serial

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
from tf2_ros import TransformBroadcaster


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# UART protocol:
#   H       : HOME servos
#   X       : ABORT current action
#   L       : Query limit switch
#   E 0     : Disable motors
#   E 1     : Enable motors
#
GRIPPER_COMMANDS = {
    'home': 'H',
    'abort': 'X',
    'limit': 'L',
    'enable': 'E 1',
    'disable': 'E 0',
}


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')

        # ==========================================================
        # 1. PARAMETERS
        # ==========================================================

        self.declare_parameter(
            'serial_port',
            '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        )

        self.declare_parameter('baud_rate', 115200)

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        self.declare_parameter('command_timeout', 0.3)

        self.declare_parameter('max_linear', 0.2)

        self.declare_parameter('max_angular', 1.0)

        # Deadband compensation
        self.declare_parameter('min_linear', 0.0)

        self.declare_parameter('min_angular', 0.0)

        # Speed and wheel balance
        self.declare_parameter('speed_scale', 0.6)

        self.declare_parameter('left_slower_percent', 8.0)

        self.declare_parameter('invert_turn', False)

        # Odometry
        self.declare_parameter('ticks_per_rev', 0.0)

        self.declare_parameter('wheel_radius', 0.0)

        # Arduino firmware:
        # HALF_TRACK_MM = 359.0 / 2.0
        # Full track width = 0.359 m
        self.declare_parameter('wheel_separation', 0.359)

        self.declare_parameter('invert_left', False)

        self.declare_parameter('invert_right', False)

        self.declare_parameter('odom_frame', 'odom')

        self.declare_parameter('base_frame', 'base_footprint')

        self.declare_parameter('odom_topic', '/odom')

        # Gripper
        self.declare_parameter(
            'gripper_command_topic',
            '/gripper/command'
        )

        self.declare_parameter(
            'gripper_status_topic',
            '/gripper/status'
        )

        self.declare_parameter(
            'gripper_state_topic',
            '/gripper/state'
        )

        # ==========================================================
        # 2. READ PARAMETERS
        # ==========================================================

        self.serial_port = self.get_parameter(
            'serial_port'
        ).value

        self.baud_rate = self.get_parameter(
            'baud_rate'
        ).value

        self.cmd_vel_topic = self.get_parameter(
            'cmd_vel_topic'
        ).value

        self.command_timeout = float(
            self.get_parameter('command_timeout').value
        )

        self.max_linear = float(
            self.get_parameter('max_linear').value
        )

        self.max_angular = float(
            self.get_parameter('max_angular').value
        )

        self.min_linear = float(
            self.get_parameter('min_linear').value
        )

        self.min_angular = float(
            self.get_parameter('min_angular').value
        )

        self.speed_scale = float(
            self.get_parameter('speed_scale').value
        )

        self.left_slower_percent = float(
            self.get_parameter('left_slower_percent').value
        )

        self.invert_turn = bool(
            self.get_parameter('invert_turn').value
        )

        self.ticks_per_rev = float(
            self.get_parameter('ticks_per_rev').value
        )

        self.wheel_radius = float(
            self.get_parameter('wheel_radius').value
        )

        self.wheel_separation = float(
            self.get_parameter('wheel_separation').value
        )

        self.invert_left = bool(
            self.get_parameter('invert_left').value
        )

        self.invert_right = bool(
            self.get_parameter('invert_right').value
        )

        self.odom_frame = self.get_parameter(
            'odom_frame'
        ).value

        self.base_frame = self.get_parameter(
            'base_frame'
        ).value

        self.odom_topic = self.get_parameter(
            'odom_topic'
        ).value

        # ==========================================================
        # 3. ODOMETRY CONFIGURATION
        # ==========================================================

        self.odom_enabled = (
            self.ticks_per_rev > 0.0
            and self.wheel_radius > 0.0
            and self.wheel_separation > 0.0
        )

        if self.odom_enabled:

            self.meters_per_tick = (
                2.0 * math.pi * self.wheel_radius
                / self.ticks_per_rev
            )

        else:

            self.meters_per_tick = 0.0

            self.get_logger().warn(
                'Odometry disabled. Set ticks_per_rev, '
                'wheel_radius and wheel_separation.'
            )

        # ==========================================================
        # 4. ROBOT STATE
        # ==========================================================

        self.linear_x = 0.0

        self.angular_z = 0.0

        self.last_command_time = None

        self.last_tx_log_time = 0.0

        self.x = 0.0

        self.y = 0.0

        self.theta = 0.0

        self.total_left = 0

        self.total_right = 0

        self.gripper_state = None

        # ==========================================================
        # 5. SERIAL CONNECTION
        # ==========================================================

        try:

            self.serial = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=0.01,
                write_timeout=0.1
            )

            # Arduino thứ nhất có thể reset khi mở serial.
            time.sleep(2.0)

            self.serial.reset_input_buffer()

            self.serial.reset_output_buffer()

            self.get_logger().info(
                f'Connected to Arduino 1: {self.serial_port}'
            )

        except serial.SerialException as error:

            raise RuntimeError(
                f'Cannot open serial port: {error}'
            )

        # ==========================================================
        # 6. ROS SUBSCRIBERS AND PUBLISHERS
        # ==========================================================

        self.subscription = self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.cmd_vel_callback,
            10
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            self.odom_topic,
            10
        )

        # Gripper status
        self.gripper_status_pub = self.create_publisher(
            String,
            self.get_parameter(
                'gripper_status_topic'
            ).value,
            10
        )

        # Arduino telemetry state:
        # 0 = idle
        # 1 = action running
        # 2 = action done
        # 3 = aborted
        self.gripper_state_pub = self.create_publisher(
            Int32,
            self.get_parameter(
                'gripper_state_topic'
            ).value,
            10
        )

        self.gripper_command_sub = self.create_subscription(
            String,
            self.get_parameter(
                'gripper_command_topic'
            ).value,
            self.gripper_command_callback,
            10
        )

        # TF
        self.tf_broadcaster = TransformBroadcaster(self)

        # ==========================================================
        # 7. TIMER
        # ==========================================================

        # Send wheel velocity at 20 Hz.
        self.timer = self.create_timer(
            0.05,
            self.send_serial_command
        )

        self.get_logger().info(
            f'SerialBridge initialized | '
            f'speed_scale={self.speed_scale:.2f} | '
            f'track={self.wheel_separation:.3f} m | '
            f'invert_turn={self.invert_turn}'
        )

        self.get_logger().info(
            f'Subscribed to {self.cmd_vel_topic}'
        )

        self.get_logger().info(
            'Gripper interface ready: '
            '/gripper/command'
        )

    # ==============================================================
    # 8. CMD_VEL CALLBACK
    # ==============================================================

    def cmd_vel_callback(self, msg):

        self.linear_x = max(
            -self.max_linear,
            min(self.max_linear, msg.linear.x)
        )

        self.angular_z = max(
            -self.max_angular,
            min(self.max_angular, msg.angular.z)
        )

        self.last_command_time = time.monotonic()

    # ==============================================================
    # 9. GRIPPER COMMAND CALLBACK
    # ==============================================================

    def gripper_command_callback(self, msg):

        command = msg.data.strip()

        if not command:
            self.get_logger().warn(
                'Empty gripper command.'
            )
            return

        command_lower = command.lower()

        line = GRIPPER_COMMANDS.get(command_lower)

        # ----------------------------------------------------------
        # SERVO COMMAND
        #
        # ROS:
        #   servo <channel> <degree>
        #
        # UART:
        #   G <channel> <degree>
        #
        # Channel: 0-3
        # Degree: 0-180
        # ----------------------------------------------------------

        if line is None:

            match = re.fullmatch(
                r'servo\s+([0-3])\s+(\d{1,3})',
                command_lower
            )

            if match:

                channel = int(match.group(1))

                degree = int(match.group(2))

                if not 0 <= degree <= 180:

                    self.get_logger().warn(
                        'Servo degree must be between 0 and 180.'
                    )

                    return

                line = f'G {channel} {degree}'

        # ----------------------------------------------------------
        # T COMMAND
        #
        # ROS:
        #   T s0 s1 s2 s3 dir delay_ms
        #
        # UART:
        #   T s0 s1 s2 s3 dir delay_ms
        #
        # Servo angle:
        #   -90 to +90
        #   999 = keep current position
        #
        # Motor direction:
        #   0 = stop
        #   1 = forward
        #   2 = reverse
        #
        # delay_ms:
        #   0-60000
        # ----------------------------------------------------------

        if line is None:

            match = re.fullmatch(
                r'T\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+'
                r'(-?\d+)\s+(\d+)\s+(\d+)',
                command,
                flags=re.IGNORECASE
            )

            if match:

                values = [int(value) for value in match.groups()]

                s0, s1, s2, s3, direction, delay_ms = values

                servo_angles = [s0, s1, s2, s3]

                valid_angles = all(
                    -90 <= angle <= 90 or angle == 999
                    for angle in servo_angles
                )

                valid_direction = direction in (0, 1, 2)

                valid_delay = 0 <= delay_ms <= 60000

                valid_motor_action = (
                    direction != 0 or delay_ms == 0
                )

                if not valid_angles:

                    self.get_logger().warn(
                        'T command rejected: servo angles must be '
                        '-90..90 or 999.'
                    )

                    return

                if not valid_direction:

                    self.get_logger().warn(
                        'T command rejected: direction must be 0, 1 or 2.'
                    )

                    return

                if not valid_delay:

                    self.get_logger().warn(
                        'T command rejected: delay must be 0..60000 ms.'
                    )

                    return

                if not valid_motor_action:

                    self.get_logger().warn(
                        'T command rejected: direction=0 requires delay=0.'
                    )

                    return

                line = (
                    f'T {s0} {s1} {s2} {s3} '
                    f'{direction} {delay_ms}'
                )

        # ----------------------------------------------------------
        # UNKNOWN COMMAND
        # ----------------------------------------------------------

        if line is None:

            self.get_logger().warn(
                f'Unknown or invalid gripper command: {command!r}'
            )

            self.get_logger().info(
                'Supported commands: home, abort, limit, '
                'enable, disable, servo <0-3> <0-180>, '
                'T <s0> <s1> <s2> <s3> <dir> <delay_ms>'
            )

            return

        # ----------------------------------------------------------
        # SEND UART COMMAND
        # ----------------------------------------------------------

        try:

            self.serial.write(
                (line + '\n').encode('ascii')
            )

            self.serial.flush()

            self.get_logger().info(
                f'TX Gripper: {line}'
            )

        except serial.SerialException as error:

            self.get_logger().error(
                f'Gripper command failed: {error}'
            )

    # ==============================================================
    # 10. SHAPE VELOCITY COMMAND
    # ==============================================================

    def shape_command(self, linear, angular):

        """
        Apply:
        - Speed scaling
        - Left/right wheel balance
        - Deadband compensation
        """

        in_place = abs(linear) < 1e-3

        track = self.wheel_separation

        if track <= 0.0:

            linear *= self.speed_scale

            angular *= self.speed_scale

        else:

            half = track / 2.0

            v_left = linear - angular * half

            v_right = linear + angular * half

            gain_right = self.speed_scale

            gain_left = (
                self.speed_scale
                * (1.0 - self.left_slower_percent / 100.0)
            )

            v_left *= gain_left

            v_right *= gain_right

            linear = (v_left + v_right) / 2.0

            angular = (v_right - v_left) / track

        linear = max(
            -self.max_linear,
            min(self.max_linear, linear)
        )

        angular = max(
            -self.max_angular,
            min(self.max_angular, angular)
        )

        if in_place:

            if 0.0 < abs(angular) < self.min_angular:

                angular = math.copysign(
                    self.min_angular,
                    angular
                )

        else:

            if 0.0 < abs(linear) < self.min_linear:

                linear = math.copysign(
                    self.min_linear,
                    linear
                )

        return linear, angular

    # ==============================================================
    # 11. SEND SERIAL COMMAND
    # ==============================================================

    def send_serial_command(self):

        now = time.monotonic()

        # ----------------------------------------------------------
        # Command timeout
        # ----------------------------------------------------------

        if (
            self.last_command_time is None
            or now - self.last_command_time > self.command_timeout
        ):

            linear = 0.0

            angular = 0.0

        else:

            linear = self.linear_x

            angular = self.angular_z

        # ----------------------------------------------------------
        # Invert turn direction
        # ----------------------------------------------------------

        if self.invert_turn:

            angular = -angular

        linear, angular = self.shape_command(
            linear,
            angular
        )

        # ----------------------------------------------------------
        # Convert ROS units to Arduino units
        #
        # Linear: m/s -> mm/s
        # Angular: rad/s -> mrad/s
        # ----------------------------------------------------------

        linear_mm_s = round(linear * 1000.0)

        angular_mrad_s = round(angular * 1000.0)

        message = (
            f'V {linear_mm_s} {angular_mrad_s}\n'
        )

        try:

            self.serial.write(
                message.encode('ascii')
            )

            # Periodic TX log
            if now - self.last_tx_log_time >= 1.0:

                self.get_logger().info(
                    f'TX Arduino 1: {message.strip()} | '
                    f'L={self.total_left} '
                    f'R={self.total_right}'
                )

                self.last_tx_log_time = now

            # ------------------------------------------------------
            # READ UART RESPONSES
            # ------------------------------------------------------

            while self.serial.in_waiting:

                line = self.serial.readline().decode(
                    'ascii',
                    errors='replace'
                ).strip()

                if not line:
                    continue

                self.get_logger().debug(
                    f'RX Arduino 1: {line}'
                )

                # Action events
                if line.startswith('A '):

                    self.handle_gripper_event(
                        line[2:].strip()
                    )

                    continue

                # Arduino warnings
                if line.startswith('!!'):

                    self.get_logger().warn(
                        f'Arduino 1: {line}'
                    )

                    continue

                # Wheel telemetry
                telemetry = self.parse_telemetry(line)

                if telemetry is not None:

                    self.handle_telemetry(telemetry)

        except serial.SerialException as error:

            self.get_logger().error(
                f'Serial communication error: {error}'
            )

    # ==============================================================
    # 12. PARSE TELEMETRY
    # ==============================================================

    def parse_telemetry(self, line):

        """
        Arduino telemetry:

        O <dt_ms> <left_ticks> <right_ticks>
          <btn_upper> <btn_lower> <lift_state>
        """

        parts = line.split()

        if len(parts) != 7 or parts[0] != 'O':

            return None

        try:

            return {
                'dt_ms': int(parts[1]),
                'left': int(parts[2]),
                'right': int(parts[3]),
                'btn_upper': int(parts[4]),
                'btn_lower': int(parts[5]),
                'lift_state': int(parts[6]),
            }

        except ValueError:

            return None

    # ==============================================================
    # 13. HANDLE GRIPPER EVENTS
    # ==============================================================

    def handle_gripper_event(self, event):

        self.get_logger().info(
            f'Gripper event: {event}'
        )

        # Publish original event string.
        self.gripper_status_pub.publish(
            String(data=event)
        )

    # ==============================================================
    # 14. HANDLE TELEMETRY
    # ==============================================================

    def handle_telemetry(self, telemetry):

        state = telemetry['lift_state']

        # Arduino state:
        # 0 = idle
        # 1 = action running
        # 2 = action done
        # 3 = aborted

        if state != self.gripper_state:

            self.gripper_state = state

            self.gripper_state_pub.publish(
                Int32(data=state)
            )

        self.total_left += telemetry['left']

        self.total_right += telemetry['right']

        if not self.odom_enabled:

            return

        dt = telemetry['dt_ms'] / 1000.0

        if dt <= 0.0:

            return

        sign_l = (
            -1.0 if self.invert_left else 1.0
        )

        sign_r = (
            -1.0 if self.invert_right else 1.0
        )

        dl = (
            sign_l
            * telemetry['left']
            * self.meters_per_tick
        )

        dr = (
            sign_r
            * telemetry['right']
            * self.meters_per_tick
        )

        ds = (dl + dr) / 2.0

        dtheta = (
            dl - dr
        ) / self.wheel_separation

        mid = self.theta + dtheta / 2.0

        self.x += ds * math.cos(mid)

        self.y += ds * math.sin(mid)

        self.theta = normalize_angle(
            self.theta + dtheta
        )

        self.publish_odometry(
            ds / dt,
            dtheta / dt
        )

    # ==============================================================
    # 15. PUBLISH ODOMETRY AND TF
    # ==============================================================

    def publish_odometry(self, v, w):

        stamp = self.get_clock().now().to_msg()

        qz = math.sin(self.theta / 2.0)

        qw = math.cos(self.theta / 2.0)

        odom = Odometry()

        odom.header.stamp = stamp

        odom.header.frame_id = self.odom_frame

        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x

        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation.z = qz

        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = v

        odom.twist.twist.angular.z = w

        self.odom_pub.publish(odom)

        # TF: odom -> base_footprint
        tf = TransformStamped()

        tf.header.stamp = stamp

        tf.header.frame_id = self.odom_frame

        tf.child_frame_id = self.base_frame

        tf.transform.translation.x = self.x

        tf.transform.translation.y = self.y

        tf.transform.rotation.z = qz

        tf.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf)

    # ==============================================================
    # 16. STOP MOTORS
    # ==============================================================

    def stop_motors(self):

        for _ in range(3):

            try:

                self.serial.write(
                    b'V 0 0\n'
                )

                self.serial.flush()

            except serial.SerialException:

                break

            time.sleep(0.02)

    # ==============================================================
    # 17. DESTROY NODE
    # ==============================================================

    def destroy_node(self):

        try:

            if (
                hasattr(self, 'serial')
                and self.serial.is_open
            ):

                self.stop_motors()

                self.serial.close()

        except serial.SerialException:

            pass

        super().destroy_node()


# ================================================================
# 18. MAIN
# ================================================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = SerialBridge()

        rclpy.spin(node)

    except (RuntimeError, KeyboardInterrupt) as error:

        if not isinstance(error, KeyboardInterrupt):

            print(error)

    finally:

        if node is not None:

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
