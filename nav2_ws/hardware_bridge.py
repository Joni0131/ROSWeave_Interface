#!/usr/bin/env python3
"""Bridge between Nav2/teleop and the ROSWeave servo topics.

The firmware exposes one target and one info topic per servo:

    /<name>_target   std_msgs/Float64       command
    /<name>_info     sensor_msgs/JointState feedback

For ``SG90_180`` the target is an absolute angle in radians in ``[0, pi]``;
for ``SG90_360`` it is a wheel speed in rad/s, clamped by the firmware.  This
node turns ``/cmd_vel`` into those two commands and turns the feedback into
the ``/odom``, ``/joint_states`` and ``odom -> base_footprint`` TF that Nav2
and RViz expect, so the real car looks exactly like the Gazebo demo.

The car is open loop: odometry integrates the *commanded* speed and steer
angle.  It drifts; AMCL with the N10 corrects ``map -> odom``.

Servo mounting is handled by two sign parameters (``steer_sign`` and
``drive_sign``) and one centre offset (``steer_center``).  The geometry
parameters must match ``urdf_model/target_car.xacro``.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def interpolate(x: float, xs: list, ys: list) -> float:
    """Piecewise-linear interpolation, with ``xs`` sorted ascending.

    Values outside the table clamp to the nearest end point.
    """
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for index in range(1, len(xs)):
        if x <= xs[index]:
            span = xs[index] - xs[index - 1]
            if span <= 0.0:
                return ys[index]
            t = (x - xs[index - 1]) / span
            return ys[index - 1] + t * (ys[index] - ys[index - 1])
    return ys[-1]


class HardwareBridge(Node):
    def __init__(self):
        super().__init__('hardware_bridge')

        # Geometry (must match target_car.xacro).
        self.wheelbase = self.declare_parameter('wheelbase', 0.260).value
        self.wheel_radius = self.declare_parameter('wheel_radius', 0.035).value
        self.max_steer = self.declare_parameter('max_steer', 0.5236).value
        # The linkage is not symmetric, so the usable lock is not either.
        # These are positive magnitudes in radians.  A non-positive value
        # falls back to max_steer, which keeps older configs working.
        self.max_steer_left = self.declare_parameter('max_steer_left', -1.0).value
        self.max_steer_right = self.declare_parameter('max_steer_right', -1.0).value
        self.max_wheel_rad_s = self.declare_parameter('max_wheel_rad_s', 8.0).value
        self.odom_scale = self.declare_parameter('odom_scale', 1.0).value

        # Servo mapping.
        self.steer_center = self.declare_parameter('steer_center', math.pi / 2.0).value
        self.steer_sign = self.declare_parameter('steer_sign', 1.0).value
        self.drive_sign = self.declare_parameter('drive_sign', 1.0).value
        # The firmware maps /drive_target linearly onto its generic 544-2400 us
        # range, while a real continuous servo uses a narrower band (about
        # 1500 us stop and 2250 us full speed for an SG90).  These two values
        # translate a wheel speed (rad/s) into the firmware target that yields
        # the correct pulse, so the firmware stays generic.
        self.drive_center = self.declare_parameter('drive_center', 0.0).value
        self.drive_scale = self.declare_parameter('drive_scale', 1.0).value
        # Servo horn angle / wheel angle. 1.0 if the linkage is 1:1.  Only used
        # when no steering table is configured.
        self.steer_ratio = self.declare_parameter('steer_ratio', 1.0).value

        # Measured steering map.  The linkage is neither linear nor symmetric:
        # left of centre it is ~2.9:1, right of centre it flattens to ~5:1 near
        # the stop.  Two parallel lists of (servo target rad, wheel angle deg)
        # pairs describe it; positive wheel angle is left.  With at least two
        # points this replaces steer_center / steer_sign / steer_ratio, and it
        # encodes them all.
        table_servo = self.declare_parameter('steer_table_servo', [0.0]).value
        table_angle = self.declare_parameter('steer_table_angle', [0.0]).value
        self.steer_table_valid = (
            len(table_servo) == len(table_angle) and len(table_servo) >= 2)
        if self.steer_table_valid:
            pairs = [
                (float(servo), float(angle))
                for servo, angle in zip(table_servo, table_angle)]
            # Command path: wheel angle (deg) -> servo target.
            by_angle = sorted(pairs, key=lambda pair: pair[1])
            self.steer_cmd_x = [angle for _, angle in by_angle]
            self.steer_cmd_y = [servo for servo, _ in by_angle]
            # Feedback path: servo target -> wheel angle (deg).
            by_servo = sorted(pairs, key=lambda pair: pair[0])
            self.steer_fb_x = [servo for servo, _ in by_servo]
            self.steer_fb_y = [angle for _, angle in by_servo]

        # ROSWeave topics.
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        steer_target_topic = self.declare_parameter('steer_target_topic', '/steer_target').value
        drive_target_topic = self.declare_parameter('drive_target_topic', '/drive_target').value
        steer_info_topic = self.declare_parameter('steer_info_topic', '/steer_info').value
        drive_info_topic = self.declare_parameter('drive_info_topic', '/drive_info').value

        # URDF joint names.  The front wheels hang off the steer links, so
        # they need their own spin joints; without them robot_state_publisher
        # cannot connect front_*_wheel_link to the tree.
        self.steer_joint = self.declare_parameter('steer_joint', 'front_left_steer_joint').value
        self.steer_joint_mirror = self.declare_parameter(
            'steer_joint_mirror', 'front_right_steer_joint').value
        self.drive_joint = self.declare_parameter('drive_joint', 'rear_left_wheel_joint').value
        self.drive_joint_mirror = self.declare_parameter(
            'drive_joint_mirror', 'rear_right_wheel_joint').value
        self.front_wheel_joint = self.declare_parameter(
            'front_wheel_joint', 'front_left_wheel_joint').value
        self.front_wheel_joint_mirror = self.declare_parameter(
            'front_wheel_joint_mirror', 'front_right_wheel_joint').value

        # Frames.
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        # Set to false when another node owns odom -> base_footprint, e.g. the
        # robot_localization EKF started by hardware_launch.py imu:=true. The
        # /odom topic is still published: it is the EKF's input.
        self.publish_tf = self.declare_parameter('publish_tf', True).value

        # Behaviour.
        publish_rate = self.declare_parameter('publish_rate', 20.0).value
        self.cmd_vel_timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value
        self.use_feedback_odom = self.declare_parameter('use_feedback_odom', False).value

        if self.wheelbase <= 0.0 or self.wheel_radius <= 0.0:
            raise ValueError('wheelbase and wheel_radius must be positive')
        if self.max_wheel_rad_s <= 0.0:
            raise ValueError('max_wheel_rad_s must be positive')
        if self.steer_ratio <= 0.0 and not self.steer_table_valid:
            raise ValueError('steer_ratio must be positive')
        if self.max_steer <= 0.0:
            raise ValueError('max_steer must be positive')
        if self.max_steer_left <= 0.0:
            self.max_steer_left = self.max_steer
        if self.max_steer_right <= 0.0:
            self.max_steer_right = self.max_steer
        publish_rate = max(1.0, float(publish_rate))

        # State.
        self.linear_velocity = 0.0      # m/s, commanded
        self.steer_angle = 0.0          # rad, joint angle (0 = straight)
        self.last_cmd_time = None
        self.last_tick_time = None

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.yaw_rate = 0.0
        self.current_velocity = 0.0
        self.wheel_angle = 0.0

        self.steer_measured = 0.0
        self.drive_measured = 0.0
        self.have_steer_info = False
        self.have_drive_info = False
        self.drive_info_time = None
        self.warned_names = set()
        self.warned_in_place = False
        self.warned_steer_limit = {'left': False, 'right': False}
        self.timed_out = False

        self.cmd_vel_sub = self.create_subscription(
            Twist, cmd_vel_topic, self.cmd_vel_callback, 10)
        self.steer_info_sub = self.create_subscription(
            JointState, steer_info_topic, self.steer_info_callback, 10)
        self.drive_info_sub = self.create_subscription(
            JointState, drive_info_topic, self.drive_info_callback, 10)

        self.steer_pub = self.create_publisher(Float64, steer_target_topic, 10)
        self.drive_pub = self.create_publisher(Float64, drive_target_topic, 10)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(1.0 / publish_rate, self.timer_callback)

        self.get_logger().info(
            f'hardware bridge up: wheelbase={self.wheelbase:.3f} m, '
            f'wheel_radius={self.wheel_radius:.3f} m, '
            f'max_steer={math.degrees(self.max_steer):.1f} deg '
            f'(left {math.degrees(self.max_steer_left):.1f}, '
            f'right {math.degrees(self.max_steer_right):.1f}), '
            f'max_wheel_rad_s={self.max_wheel_rad_s:.1f}')
        if self.steer_table_valid:
            self.get_logger().info(
                f'steering table: {len(self.steer_cmd_x)} points, '
                f'{self.steer_cmd_x[0]:.1f}..{self.steer_cmd_x[-1]:.1f} deg')
            # Asking for more than the table covers silently clamps the servo
            # target, so the wheels stop short of the requested angle.
            table_left = self.steer_cmd_x[-1]
            table_right = -self.steer_cmd_x[0]
            if math.degrees(self.max_steer_left) > table_left + 1e-6:
                self.get_logger().warn(
                    f'max_steer_left is {math.degrees(self.max_steer_left):.1f} '
                    f'deg but the table only covers {table_left:.1f} deg')
            if math.degrees(self.max_steer_right) > table_right + 1e-6:
                self.get_logger().warn(
                    f'max_steer_right is {math.degrees(self.max_steer_right):.1f} '
                    f'deg but the table only covers {table_right:.1f} deg')
        else:
            self.get_logger().info(
                f'steering linear: center={self.steer_center:.3f}, '
                f'sign={self.steer_sign:+.1f}, ratio={self.steer_ratio:.2f}')
        if not self.publish_tf:
            self.get_logger().info(
                'publish_tf=false: an external node owns odom -> base_footprint')

    # ------------------------------------------------------------------
    # Subscribers
    # ------------------------------------------------------------------
    def cmd_vel_callback(self, message: Twist):
        linear = message.linear.x
        angular = message.angular.z
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.get_logger().warn('Ignoring non-finite /cmd_vel')
            return

        max_linear = self.max_wheel_rad_s * self.wheel_radius
        linear = clamp(linear, -max_linear, max_linear)

        if abs(linear) < 1e-3:
            # A mechanical Ackermann car cannot rotate in place. Stop the
            # drive and hold the current steer angle.
            if abs(angular) > 1e-3 and not self.warned_in_place:
                self.warned_in_place = True
                self.get_logger().warn(
                    'Ackermann car cannot rotate in place; ignoring angular.z '
                    'while linear.x is ~0')
            self.linear_velocity = 0.0
        else:
            requested = math.atan(self.wheelbase * angular / linear)
            if requested >= 0.0:
                limit = self.max_steer_left
                side = 'left'
            else:
                limit = self.max_steer_right
                side = 'right'
            if abs(requested) > limit:
                if not self.warned_steer_limit[side]:
                    self.warned_steer_limit[side] = True
                    self.get_logger().warn(
                        f'steering request {math.degrees(requested):+.1f} deg '
                        f'exceeds the {side} lock '
                        f'({math.degrees(limit):.1f} deg); clamping. Lower '
                        f'linear speed or raise max_steer_{side} if the wheels '
                        f'can actually reach it.')
                requested = math.copysign(limit, requested)
            self.steer_angle = requested
            self.linear_velocity = linear

        self.last_cmd_time = self.get_clock().now()
        self.timed_out = False

    def steer_info_callback(self, message: JointState):
        self.have_steer_info = True
        if message.position:
            # The firmware reports the absolute servo angle; convert it to a
            # joint angle relative to straight ahead.
            self.steer_measured = self._target_to_steer_angle(message.position[0])
        self._warn_about_name(message, self.steer_joint, 'steer')

    def drive_info_callback(self, message: JointState):
        self.have_drive_info = True
        self.drive_info_time = self.get_clock().now()
        if message.velocity:
            # The firmware echoes the mapped drive target, not a true speed:
            #   target = drive_center + drive_sign * drive_scale * wheel_speed
            # Undo that so the odom can use the wheel speed the firmware is
            # actually executing, which also carries its Wi-Fi arrival time.
            raw = message.velocity[0]
            if abs(self.drive_scale) > 1e-9:
                self.drive_measured = (
                    (raw - self.drive_center) / (self.drive_sign * self.drive_scale))
            else:
                self.drive_measured = self.drive_sign * raw
        self._warn_about_name(message, self.drive_joint, 'drive')

    def _warn_about_name(self, message: JointState, expected: str, kind: str):
        if not message.name or message.name[0] == expected:
            return
        actual = message.name[0]
        if actual not in self.warned_names:
            self.warned_names.add(actual)
            self.get_logger().warn(
                f'Firmware {kind} joint is "{actual}" but the URDF expects '
                f'"{expected}". Set config.jointName to "{expected}" or update '
                f'steer_joint/drive_joint in hardware_bridge.yaml.')

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def timer_callback(self):
        now = self.get_clock().now()
        dt = 0.0
        if self.last_tick_time is not None:
            dt = (now - self.last_tick_time).nanoseconds * 1e-9
        self.last_tick_time = now

        self._apply_timeout(now)
        self._integrate(dt, now)
        self._publish_commands()
        self._publish_odometry(now)
        self._publish_joint_states(now)

    def _apply_timeout(self, now):
        if self.cmd_vel_timeout <= 0.0 or self.last_cmd_time is None:
            return
        age = (now - self.last_cmd_time).nanoseconds * 1e-9
        if age > self.cmd_vel_timeout:
            if not self.timed_out:
                self.get_logger().warn(
                    f'No /cmd_vel for {age:.2f} s; stopping the drive')
                self.timed_out = True
            self.linear_velocity = 0.0
            # Keep the steer angle: stopping with the wheels straight would
            # jerk the car if it is still rolling.

    def _integrate(self, dt: float, now):
        if dt <= 0.0:
            return
        # A suspend/resume or a stalled process must not teleport the odom.
        dt = min(dt, 0.5)
        velocity = self.linear_velocity * self.odom_scale
        steer = self.steer_angle
        if self.use_feedback_odom:
            # Prefer the firmware's echoed command: it only changes when the
            # target actually arrives, so the odom starts and stops with the
            # car instead of with the bridge's own clock (Wi-Fi delay).
            # Fall back to the commanded speed if the feedback goes stale.
            fresh = (
                self.have_drive_info and self.drive_info_time is not None
                and (now - self.drive_info_time).nanoseconds * 1e-9 <= 0.5)
            if fresh:
                velocity = self.drive_measured * self.wheel_radius * self.odom_scale
            if self.have_steer_info:
                steer = self.steer_measured
        self.yaw_rate = velocity / self.wheelbase * math.tan(steer)
        self.current_velocity = velocity
        self.odom_x += velocity * math.cos(self.odom_yaw) * dt
        self.odom_y += velocity * math.sin(self.odom_yaw) * dt
        self.odom_yaw = normalize_angle(self.odom_yaw + self.yaw_rate * dt)
        self.wheel_angle += (velocity / self.wheel_radius) * dt

    def _steer_angle_to_target(self, angle: float) -> float:
        """Wheel angle (rad, +left) -> absolute servo target (rad)."""
        if self.steer_table_valid:
            return interpolate(
                math.degrees(angle), self.steer_cmd_x, self.steer_cmd_y)
        return self.steer_center + self.steer_sign * angle * self.steer_ratio

    def _target_to_steer_angle(self, target: float) -> float:
        """Absolute servo target (rad) -> wheel angle (rad, +left)."""
        if self.steer_table_valid:
            return math.radians(
                interpolate(target, self.steer_fb_x, self.steer_fb_y))
        return self.steer_sign * (target - self.steer_center) / self.steer_ratio

    def _publish_commands(self):
        steer = Float64()
        steer.data = clamp(
            self._steer_angle_to_target(self.steer_angle), 0.0, math.pi)
        self.steer_pub.publish(steer)

        drive = Float64()
        wheel_speed = self.linear_velocity / self.wheel_radius
        drive.data = clamp(
            self.drive_center + self.drive_sign * self.drive_scale * wheel_speed,
            -self.max_wheel_rad_s, self.max_wheel_rad_s)
        self.drive_pub.publish(drive)

    def _publish_odometry(self, now):
        stamp = now.to_msg()
        orientation_z = math.sin(self.odom_yaw / 2.0)
        orientation_w = math.cos(self.odom_yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = orientation_z
        odom.pose.pose.orientation.w = orientation_w
        odom.twist.twist.linear.x = self.current_velocity
        odom.twist.twist.angular.z = self.yaw_rate
        self._set_covariances(odom)
        self.odom_pub.publish(odom)

        if not self.publish_tf:
            # An external filter (e.g. the robot_localization EKF) owns the
            # odom -> base_footprint transform; publishing it here too would
            # fight over the same TF edge.
            return

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.odom_x
        transform.transform.translation.y = self.odom_y
        transform.transform.rotation.z = orientation_z
        transform.transform.rotation.w = orientation_w
        self.tf_broadcaster.sendTransform(transform)

    @staticmethod
    def _set_covariances(odom: Odometry):
        # Planar robot: x, y and yaw are meaningful, the rest is unknown.
        pose = [0.01, 0.01, 1e6, 1e6, 1e6, 0.05]
        twist = [0.01, 1e6, 1e6, 1e6, 1e6, 0.05]
        for index, value in enumerate(pose):
            odom.pose.covariance[index * 7] = value
        for index, value in enumerate(twist):
            odom.twist.covariance[index * 7] = value

    def _publish_joint_states(self, now):
        if self.have_steer_info:
            steer = self.steer_measured
        else:
            steer = self.steer_angle
        wheel_velocity = self.current_velocity / self.wheel_radius

        message = JointState()
        message.header.stamp = now.to_msg()
        message.name = [
            self.steer_joint,
            self.steer_joint_mirror,
            self.drive_joint,
            self.drive_joint_mirror,
            self.front_wheel_joint,
            self.front_wheel_joint_mirror,
        ]
        # One physical servo drives both front wheels through the linkage and
        # one drives the solid rear axle, so mirror the values.  All four
        # wheels roll at the same rate (the Ackermann speed difference is
        # ignored; it is invisible at this scale).
        message.position = [
            steer, steer,
            self.wheel_angle, self.wheel_angle,
            self.wheel_angle, self.wheel_angle,
        ]
        message.velocity = [
            0.0, 0.0,
            wheel_velocity, wheel_velocity,
            wheel_velocity, wheel_velocity,
        ]
        self.joint_state_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the drive servo immediately: it holds whatever velocity PWM it
        # last received, so tearing down without a neutral command would leave
        # the wheels spinning until the firmware watchdog notices the gap.
        node.linear_velocity = 0.0
        node._publish_commands()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
