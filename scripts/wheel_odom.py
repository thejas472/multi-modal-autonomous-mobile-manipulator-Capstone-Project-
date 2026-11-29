#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped



class WheelOdometry(Node):

    def __init__(self):
        super().__init__('wheel_odometry')

        # Calibrated robot parameters
        self.wheel_radius = 0.035
        self.track_width = 0.360

        self.left_ticks_per_rev = 777.7
        self.right_ticks_per_rev = 777.67

        self.left_sign = -1.0
        self.right_sign = 1.0

        self.left_distance_per_tick = (
            2.0 * math.pi * self.wheel_radius /
            self.left_ticks_per_rev
        )

        self.right_distance_per_tick = (
            2.0 * math.pi * self.wheel_radius /
            self.right_ticks_per_rev
        )

        self.previous_left = None
        self.previous_right = None
        self.previous_time = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        encoder_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            Int32MultiArray,
            '/wheel_ticks',
            self.encoder_callback,
            encoder_qos
        )

        self.pub = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # Dynamic TF broadcaster: odom -> base_footprint
        

        self.get_logger().info(
            'Wheel odometry started with TF broadcasting'
        )

    def encoder_callback(self, msg):

        if len(msg.data) < 2:
            return

        now = self.get_clock().now()

        left_ticks = self.left_sign * msg.data[0]
        right_ticks = self.right_sign * msg.data[1]

        if self.previous_left is None:
            self.previous_left = left_ticks
            self.previous_right = right_ticks
            self.previous_time = now
            return

        dt = (now - self.previous_time).nanoseconds / 1e9

        if dt <= 0.0:
            return

        delta_left = left_ticks - self.previous_left
        delta_right = right_ticks - self.previous_right

        self.previous_left = left_ticks
        self.previous_right = right_ticks
        self.previous_time = now

        left_distance = delta_left * self.left_distance_per_tick
        right_distance = delta_right * self.right_distance_per_tick

        distance = (left_distance + right_distance) / 2.0

        delta_yaw = (
            (right_distance - left_distance) / self.track_width
        )

        self.x += distance * math.cos(self.yaw + delta_yaw / 2.0)
        self.y += distance * math.sin(self.yaw + delta_yaw / 2.0)
        self.yaw += delta_yaw

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # Publish odometry
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = distance / dt
        odom.twist.twist.angular.z = delta_yaw / dt

        pose_variances = [
            0.0025,
            0.0025,
            1e6,
            1e6,
            1e6,
            0.01
        ]

        twist_variances = [
            0.0025,
            1e6,
            1e6,
            1e6,
            1e6,
            0.0025
        ]

        odom.pose.covariance = [0.0] * 36
        odom.twist.covariance = [0.0] * 36

        for i, variance in enumerate(pose_variances):
            odom.pose.covariance[i * 6 + i] = variance

        for i, variance in enumerate(twist_variances):
            odom.twist.covariance[i * 6 + i] = variance

        self.pub.publish(odom)

        


def main(args=None):
    rclpy.init(args=args)

    node = WheelOdometry()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
