import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

from nav_core.utils.grid_map import GridMap

class MapListener(Node):
    def __init__(self):
        super().__init__('map_listener')

        self.map = None
        self.map_received = False

        self.create_subscription(OccupancyGrid,'/map',self.map_cb,10)

    def map_cb(self, msg):
        self.map = GridMap(msg)
        self.map_received = True

        self.get_logger().info(f'Map received: {msg.info.width} x {msg.info.height} 'f'(res {msg.info.resolution})')

def main():
    rclpy.init()
    node = MapListener()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
