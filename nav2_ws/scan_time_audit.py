#!/usr/bin/env python3
"""Measure how far /scan timestamps are from the host clock, live.

The N10 stamps each scan on the ESP32 with the micro-ROS epoch
(rmw_uros_epoch_nanos), while every host-side TF in this stack is stamped
with the host clock. The two only agree while the periodic
rmw_uros_sync_session() offset is correct, so this node reports, per window:

  age       host_now - scan_stamp (positive = scan is old)
  future    how many stamps were ahead of host_now (negative age)
  gaps      intervals with no scan at all (delivery or publish stall)
  jumps     largest backward/forward change between consecutive stamps

Interpretation:
  * age ~0.01-0.05 s, no future samples, monotonic stamps  -> healthy
  * future samples / age oscillating by seconds            -> epoch offset
                                                              is stepping
  * age grows smoothly without new messages, then a burst  -> delivery stall
                                                              (agent/host starved)
  * stamps stepping backward while wall time advances      -> clock correction
                                                              (host NTP step or
                                                              bad sync estimate)

It is read-only: it subscribes and prints, and never republishes /scan.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class ScanTimeAudit(Node):
    def __init__(self):
        super().__init__('scan_time_audit')

        self.topic = self.declare_parameter('topic', '/scan').value
        self.window = float(self.declare_parameter('window', 10.0).value)
        self.gap_threshold = float(
            self.declare_parameter('gap_threshold', 0.3).value)

        qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(LaserScan, self.topic, self._on_scan, qos)
        self.create_timer(self.window, self._report)

        self._reset()
        self._last_window_start = self.get_clock().now().nanoseconds
        self.get_logger().info(
            f'auditing {self.topic}: window {self.window:.0f} s, '
            f'gap threshold {self.gap_threshold:.2f} s')

    def _reset(self):
        self.count = 0
        self.age_min = None
        self.age_max = None
        self.age_sum = 0.0
        self.future = 0
        self.stale = 0          # age > 1 s (collision_monitor source_timeout)
        self.gaps = 0
        self.gap_max = 0.0
        self.jump_back_max = 0.0
        self.jump_fwd_max = 0.0
        self.last_stamp_ns = None
        self.last_msg_ns = None
        self.first_stamp_ns = None

    def _on_scan(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + \
            int(msg.header.stamp.nanosec)
        age = (now_ns - stamp_ns) / 1e9

        self.count += 1
        self.age_sum += age
        self.age_min = age if self.age_min is None else min(self.age_min, age)
        self.age_max = age if self.age_max is None else max(self.age_max, age)
        if age < 0.0:
            self.future += 1
        if age > 1.0:
            self.stale += 1

        if self.first_stamp_ns is None:
            self.first_stamp_ns = stamp_ns

        if self.last_msg_ns is not None:
            gap = (now_ns - self.last_msg_ns) / 1e9
            if gap > self.gap_threshold:
                self.gaps += 1
                self.gap_max = max(self.gap_max, gap)
            delta = (stamp_ns - self.last_stamp_ns) / 1e9
            if delta < 0.0:
                self.jump_back_max = max(self.jump_back_max, -delta)
            else:
                self.jump_fwd_max = max(self.jump_fwd_max, delta)

        self.last_stamp_ns = stamp_ns
        self.last_msg_ns = now_ns

        # Immediate warnings for the two failure modes that wreck TF.
        if age < -0.05:
            self.get_logger().warning(
                f'scan stamp {-age:.3f} s in the FUTURE of host time')
        elif age > 1.0:
            self.get_logger().warning(
                f'scan is {age:.3f} s old (collision_monitor drops >1.0 s)')

    def _report(self):
        now_ns = self.get_clock().now().nanoseconds
        elapsed = (now_ns - self._last_window_start) / 1e9
        self._last_window_start = now_ns

        if self.count == 0:
            self.get_logger().warning(
                f'no {self.topic} messages in {elapsed:.1f} s')
            self._reset()
            return

        rate = self.count / elapsed
        mean = self.age_sum / self.count
        self.get_logger().info(
            f'{rate:5.1f} Hz | age min/mean/max '
            f'{self.age_min * 1e3:7.1f}/{(mean * 1e3):7.1f}/'
            f'{self.age_max * 1e3:7.1f} ms | future {self.future} '
            f'stale>1s {self.stale} | gaps>{self.gap_threshold:.2f}s '
            f'{self.gaps} (max {self.gap_max:.2f} s) | stamp jump '
            f'-{self.jump_back_max:.3f}/+{self.jump_fwd_max:.3f} s')
        self._reset()


def main():
    rclpy.init()
    node = ScanTimeAudit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
