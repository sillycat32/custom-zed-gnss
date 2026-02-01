import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import math

class OdomListener(Node):
    def __init__(self):
        super().__init__('odom_listener')

        self.pose = None
        self.twist = None

        self.create_subscription(Odometry,'/odometry/gps',self.odom_cb,10)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = self.quaternion_to_yaw(q)

        self.pose = (p.x, p.y, yaw)
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def quaternion_to_yaw(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

def main():
    rclpy.init()
    node = OdomListener()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
