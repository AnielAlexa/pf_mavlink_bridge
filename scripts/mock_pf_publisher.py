#!/usr/bin/env python3
# Drives the ROS side of pf_mavlink_bridge with the topics PF would publish.
# FC is real — this only fakes particle_filter_loc_cpp.
#
#   ros2 run pf_mavlink_bridge mock_pf_publisher.py
# or
#   python3 mock_pf_publisher.py --rate 30 --lat 47.397 --lon 8.545 --alt 488

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String, UInt8


class MockPF(Node):
    def __init__(self, args):
        super().__init__('mock_pf_publisher')
        self.args = args

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        odom_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.pub_origin = self.create_publisher(NavSatFix, '/pf_geo_loc/origin', latched)
        self.pub_reset  = self.create_publisher(UInt8,     '/pf_geo_loc/reset_counter', latched)
        self.pub_odom   = self.create_publisher(Odometry,  '/pf_geo_loc/odom_local', odom_qos)

        self.sub_status = self.create_subscription(
            String, '/pf_geo_loc/bridge_status', self.on_status, 10)

        # Publish latched origin + reset_counter once at startup.
        self.create_timer(0.5, self.send_latched_once)
        self._latched_sent = False

        # Drive odom at requested rate (small circle so we can see motion).
        period = 1.0 / max(args.rate, 1.0)
        self.t0 = time.monotonic()
        self.create_timer(period, self.send_odom)

        # Print status no more than once per second.
        self.last_status_print = 0.0

    def send_latched_once(self):
        if self._latched_sent:
            return
        nsf = NavSatFix()
        nsf.header.stamp = self.get_clock().now().to_msg()
        nsf.header.frame_id = 'map'
        nsf.latitude  = self.args.lat
        nsf.longitude = self.args.lon
        nsf.altitude  = self.args.alt
        self.pub_origin.publish(nsf)

        rc = UInt8()
        rc.data = 0
        self.pub_reset.publish(rc)

        self.get_logger().info(
            f'origin latched: lat={self.args.lat} lon={self.args.lon} alt={self.args.alt}')
        self._latched_sent = True

    def send_odom(self):
        t = time.monotonic() - self.t0
        r = self.args.radius
        # ENU: x=east, y=north
        x = r * math.cos(0.5 * t)
        y = r * math.sin(0.5 * t)
        yaw = 0.5 * t  # ENU yaw, CCW from east
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        # Modest variances so the bridge has something non-zero to forward.
        cov = [0.0] * 36
        cov[0]  = 0.04   # var east
        cov[7]  = 0.04   # var north
        cov[35] = 0.01   # var yaw
        msg.pose.covariance = cov
        self.pub_odom.publish(msg)

    def on_status(self, msg: String):
        now = time.monotonic()
        if now - self.last_status_print < 1.0:
            return
        self.last_status_print = now
        self.get_logger().info(f'bridge_status: {msg.data}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rate',   type=float, default=30.0, help='odom rate Hz')
    ap.add_argument('--radius', type=float, default=2.0,  help='ENU circle radius m')
    ap.add_argument('--lat',    type=float, default=47.397742)
    ap.add_argument('--lon',    type=float, default=8.545594)
    ap.add_argument('--alt',    type=float, default=488.0)
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = MockPF(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
