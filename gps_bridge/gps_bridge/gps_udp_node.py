import socket
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

def nmea_to_deg(raw, direction):
    if not raw:
        return None
    deg_len = 2 if direction in ['N', 'S'] else 3
    deg = float(raw[:deg_len])
    minutes = float(raw[deg_len:])
    val = deg + minutes / 60.0
    if direction in ['S', 'W']:
        val *= -1
    return val

class GPSUDPNode(Node):
    def __init__(self):
        super().__init__('gps_udp_node')
        self.pub = self.create_publisher(NavSatFix, '/gps/fix', 10)

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 5005))
        sock.setblocking(False)
        self.sock = sock

        self.create_timer(0.2, self.read_socket)

    def read_socket(self):
        try:
            data, _ = self.sock.recvfrom(2048)
            line = data.decode(errors='ignore').strip()

            # Expect RMC sentence
            if not line.startswith('$GPRMC'):
                return

            parts = line.split(',')
            if len(parts) < 7 or parts[2] != 'A':
                return  # no valid fix

            lat = nmea_to_deg(parts[3], parts[4])
            lon = nmea_to_deg(parts[5], parts[6])

            if lat is None or lon is None:
                return

            msg = NavSatFix()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'gps'

            msg.status.status = NavSatStatus.STATUS_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS

            msg.latitude = lat
            msg.longitude = lon
            msg.altitude = 0.0  # ignored (2D mode)

            msg.position_covariance = [
                9.0, 0.0, 0.0,
                0.0, 9.0, 0.0,
                0.0, 0.0, 99999.0
            ]
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

            self.pub.publish(msg)

        except BlockingIOError:
            pass

def main():
    rclpy.init()
    node = GPSUDPNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
