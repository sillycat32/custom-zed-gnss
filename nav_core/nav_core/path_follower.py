import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist
import math


class PathFollower(Node):
    def __init__(self):
        super().__init__('path_follower')

        self.create_subscription(Path, '/planned_path', self.path_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.current_path = None
        self.current_pose = None

        self.timer = self.create_timer(0.1, self.control_loop)

        # Tuning params (VERY IMPORTANT)
        self.max_linear = 0.4      # m/s
        self.max_angular = 1.0     # rad/s
        self.goal_tolerance = 0.3  # meters
        self.kp_ang = 1.5

        self.get_logger().info("✅ Path follower started")

    def path_cb(self, msg: Path):
        if len(msg.poses) == 0:
            return
        self.current_path = msg

    def odom_cb(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def control_loop(self):
        if self.current_path is None or self.current_pose is None:
            return

        # Take first waypoint in path
        target = self.current_path.poses[0].pose.position
        pos = self.current_pose.position

        # Robot yaw
        q = self.current_pose.orientation
        yaw = self.quat_to_yaw(q)

        dx = target.x - pos.x
        dy = target.y - pos.y
        dist = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx)
        yaw_err = self.normalize_angle(target_yaw - yaw)

        cmd = Twist()

        # Rotate in place if badly misaligned
        if abs(yaw_err) > 0.4:
            cmd.linear.x = 0.0
            cmd.angular.z = self.clamp(self.kp_ang * yaw_err,
                                        -self.max_angular,
                                        self.max_angular)
        else:
            cmd.linear.x = min(self.max_linear, 0.5 * dist)
            cmd.angular.z = self.clamp(self.kp_ang * yaw_err,
                                        -self.max_angular,
                                        self.max_angular)

        # Stop if very close
        if dist < self.goal_tolerance:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"dist={dist:.2f} yaw_err={math.degrees(yaw_err):.1f}° "
            f"v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}"
        )

    @staticmethod
    def quat_to_yaw(q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_angle(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    @staticmethod
    def clamp(val, vmin, vmax):
        return max(vmin, min(vmax, val))


def main():
    rclpy.init()
    node = PathFollower()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
