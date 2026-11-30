#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPosePublisher(Node):
    """Seed AMCL with a default pose until it reports that it is localized.

    AMCL does not publish map -> odom until it has an initial pose.  Nav2 is
    started at the same time as this node, so a fixed number of messages can
    be sent before AMCL has even created its /initialpose subscription.  Keep
    publishing until /amcl_pose appears, then stop so a later manual
    "2D Pose Estimate" is never overridden.
    """

    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_pose_callback,
            10,
        )
        self.sent = 0
        self.max_messages = 120
        self.done = False
        self.timer = self.create_timer(1.0, self.publish_initial_pose)
        self.get_logger().info(
            'Publishing default AMCL initial pose at (0, 0, 0 rad) until AMCL localizes')

    def amcl_pose_callback(self, _message):
        if not self.done:
            self.done = True
            self.timer.cancel()
            self.get_logger().info(
                'AMCL is localized; stopped publishing the default initial pose')

    def publish_initial_pose(self):
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.pose.pose.position.x = 0.0
        message.pose.pose.position.y = 0.0
        message.pose.pose.position.z = 0.0
        message.pose.pose.orientation.w = 1.0
        message.pose.covariance = [0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]
        self.publisher.publish(message)
        self.sent += 1
        if self.sent >= self.max_messages:
            self.done = True
            self.timer.cancel()
            self.get_logger().warn(
                'AMCL never reported a pose; stopped publishing the default initial pose')


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
