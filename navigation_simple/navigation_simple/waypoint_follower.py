#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class WaypointController(Node):

    def __init__(self):
        super().__init__('waypoint_controller')

        # ---- Waypoint (CHANGE THIS) ----
        self.goal_x = 2.0
        self.goal_y = 0.0

        # ---- Control parameters (SAFE DEFAULTS) ----
        self.max_linear = 0.2        # m/s
        self.max_angular = 0.6       # rad/s
        self.kp_ang = 1.2
        self.kp_lin = 0.4

        self.heading_deadband = math.radians(5)  # 5 degrees
        self.goal_tolerance = 0.2                 # meters

        # ---- ROS ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_callback,
            10
        )

        self.get_logger().info('✅ Waypoint controller started')

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q)

        dx = self.goal_x - x
        dy = self.goal_y - y
        distance = math.sqrt(dx*dx + dy*dy)

        angle_to_goal = math.atan2(dy, dx)

        heading_error = angle_to_goal - yaw
        heading_error = math.atan2(
            math.sin(heading_error),
            math.cos(heading_error)
        )

        # ---- DEBUG OUTPUT ----
        self.get_logger().info(
            f"x={x:.2f}, y={y:.2f}, "
            f"yaw={math.degrees(yaw):.1f}°, "
            f"target={math.degrees(angle_to_goal):.1f}°, "
            f"error={math.degrees(heading_error):.1f}°, "
            f"dist={distance:.2f}"
        )

        cmd = Twist()

        # ---- STOP if reached ----
        if distance < self.goal_tolerance:
            self.get_logger().info('🎯 Waypoint reached')
            self.cmd_pub.publish(Twist())
            return

        # ---- ROTATE IN PLACE if misaligned ----
        if abs(heading_error) > self.heading_deadband:
            cmd.angular.z = max(
                -self.max_angular,
                min(self.max_angular, self.kp_ang * heading_error)
            )
            cmd.linear.x = 0.0

        # ---- DRIVE FORWARD when aligned ----
        else:
            cmd.angular.z = 0.0
            cmd.linear.x = min(self.max_linear, self.kp_lin * distance)

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = WaypointController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
