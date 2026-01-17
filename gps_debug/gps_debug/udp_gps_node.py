#!/usr/bin/env python3

import socket
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import NavSatFix, NavSatStatus


class UdpGpsNode(Node):

    def __init__(self):
        super().__init__('gps_udp_node')

        # Parameters
        self.declare_parameter('port', 5005)
        self.declare_parameter('frame_id', 'gps')

        port = self.get_parameter('port').value
        self.frame_id = self.get_parameter('frame_id').value

        # Publisher (SENSOR_DATA QoS)
        self.publisher_ = self.create_publisher(
            NavSatFix,
            '/gps/fix',
            QoSPresetProfiles.SENSOR_DATA.value
        )

        # UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(('', port))
        except OSError as e:
            self.get_logger().fatal(f'❌ Failed to bind UDP port {port}: {e}')
            raise

        self.get_logger().info(f'📡 UDP GPS node listening on port {port}')
        self.get_logger().info('⏳ Waiting for incoming UDP packets...')

        # Start receiver thread
        self.thread = threading.Thread(target=self.recv_loop, daemon=True)
        self.thread.start()

    # ------------------------
    # UDP receive loop
    # ------------------------
    def recv_loop(self):
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(4096)
                text = data.decode(errors='ignore').strip()

                self.get_logger().debug(f'📥 Packet received from {addr}')
                self.get_logger().debug(text)

                for line in text.splitlines():
                    sentence_type = line.split(',')[0]

                    if sentence_type.endswith('GGA'):
                        self.handle_gga(line)
                    elif sentence_type.endswith('RMC'):
                        self.handle_rmc(line)

            except Exception as e:
                self.get_logger().error(f'UDP error: {e}')

    # ------------------------
    # GGA parser
    # ------------------------
    def handle_gga(self, sentence):
        try:
            fields = sentence.split(',')

            lat_raw, lat_dir = fields[2], fields[3]
            lon_raw, lon_dir = fields[4], fields[5]

            if not lat_raw or not lon_raw:
                return

            lat = self.nmea_to_deg(lat_raw, lat_dir)
            lon = self.nmea_to_deg(lon_raw, lon_dir)

            self.publish_fix(lat, lon, source='GGA')

        except Exception as e:
            self.get_logger().error(f'Failed to parse GGA: {e}')

    # ------------------------
    # RMC parser (USED BY YOUR PHONE)
    # ------------------------
    def handle_rmc(self, sentence):
        try:
            fields = sentence.split(',')

            status = fields[2]
            if status != 'A':  # A = valid fix
                return

            lat_raw, lat_dir = fields[3], fields[4]
            lon_raw, lon_dir = fields[5], fields[6]

            if not lat_raw or not lon_raw:
                return

            lat = self.nmea_to_deg(lat_raw, lat_dir)
            lon = self.nmea_to_deg(lon_raw, lon_dir)

            self.publish_fix(lat, lon, source='RMC')

        except Exception as e:
            self.get_logger().error(f'Failed to parse RMC: {e}')

    # ------------------------
    # Publish NavSatFix
    # ------------------------
    def publish_fix(self, lat, lon, source='GPS'):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = 0.0

        # Conservative phone GPS covariance (~3 m)
        msg.position_covariance = [
            9.0, 0.0, 0.0,
            0.0, 9.0, 0.0,
            0.0, 0.0, 100.0
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self.publisher_.publish(msg)

        self.get_logger().info(
            f'📍 Published GPS fix ({source}): lat={lat:.6f}, lon={lon:.6f}'
        )

    # ------------------------
    # NMEA → degrees conversion
    # ------------------------
    @staticmethod
    def nmea_to_deg(raw, direction):
        # Latitude: ddmm.mmmm
        # Longitude: dddmm.mmmm
        deg_len = 3 if direction in ('E', 'W') else 2

        deg = float(raw[:deg_len])
        minutes = float(raw[deg_len:])
        value = deg + minutes / 60.0

        if direction in ('S', 'W'):
            value *= -1

        return value


def main():
    rclpy.init()
    node = UdpGpsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
