#!/usr/bin/env python3
"""Relay the ROSWeave firmware IMU topics onto the standard contract topics.

The firmware MPU-9250 component publishes ``sensor_msgs/Imu`` on
``<name>_info`` and ``sensor_msgs/MagneticField`` on ``<name>_mag`` (a
component called ``IMU_1`` publishes ``/IMU_1_info`` and ``/IMU_1_mag``).
This node forwards both unchanged to ``/imu/data`` and ``/imu/mag`` so
consumers - the robot_localization EKF, RViz, future filters - keep working
when the firmware component is renamed or moved to another board.

Messages are republished as received; the firmware stamp (agent-synced epoch
time) is kept, because the EKF fuses it against the bridge odometry on the
same clock.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, MagneticField


class ImuRelay(Node):
    def __init__(self):
        super().__init__('imu_relay')

        imu_info_topic = self.declare_parameter(
            'imu_info_topic', '/IMU_1_info').value
        mag_info_topic = self.declare_parameter(
            'mag_info_topic', '/IMU_1_mag').value
        imu_out_topic = self.declare_parameter(
            'imu_out_topic', '/imu/data').value
        mag_out_topic = self.declare_parameter(
            'mag_out_topic', '/imu/mag').value
        relay_magnetometer = self.declare_parameter(
            'relay_magnetometer', True).value

        # Best-effort in: the firmware publisher QoS may change, and a
        # best-effort subscription accepts both reliable and best-effort
        # publishers. Default (reliable) out for the EKF and RViz.
        sensor_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.imu_pub = self.create_publisher(Imu, imu_out_topic, 10)
        self.imu_sub = self.create_subscription(
            Imu, imu_info_topic, self.imu_callback, sensor_qos)
        self.get_logger().info(
            f'relaying IMU: {imu_info_topic} -> {imu_out_topic}')

        self.mag_pub = None
        if relay_magnetometer:
            self.mag_pub = self.create_publisher(MagneticField, mag_out_topic, 10)
            self.mag_sub = self.create_subscription(
                MagneticField, mag_info_topic, self.mag_callback, sensor_qos)
            self.get_logger().info(
                f'relaying magnetometer: {mag_info_topic} -> {mag_out_topic}')

    def imu_callback(self, message: Imu):
        self.imu_pub.publish(message)

    def mag_callback(self, message: MagneticField):
        self.mag_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ImuRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()