#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import sys
import termios
import tty
import select
import time


class KeyboardSerial(Node):

    def __init__(self):
        super().__init__('keyboard_serial')

        # ---------- SERIAL ----------
        self.ser = serial.Serial(
            port='/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066DFF3138504B3043031648-if02',
            baudrate=115200,
            timeout=0
        )

        # ---------- STATE ----------
        self.direction = 'S'
        self.last_sent_direction = None
        self.speed = 150

        self.color = 'R'   # RED = autonomous
        self.manual_active = False

        self.linear_threshold = 0.01
        self.angular_threshold = 0.01

        self.last_key_time = 0.0
        self.last_cmd_time = 0.0

        self.manual_timeout = 0.15
        self.cmd_timeout = 0.15

        self.stop_sent = True

        # ---------- CMD_VEL ----------
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ---------- TERMINAL ----------
        self.fd = sys.stdin.fileno()
        self.old_term = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

        # ---------- TIMER ----------
        self.timer = self.create_timer(0.01, self.loop)

        self.get_logger().info(
            "Keyboard overrides /cmd_vel | WASD move | ↑↓ speed"
        )

    def get_key(self):
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if r:
            return sys.stdin.read(1)
        return None

    def send(self):
        msg = f"{self.direction},{self.color},{self.speed}\n"
        self.ser.write(msg.encode())
        self.get_logger().info(f"TX -> {msg.strip()}")
        self.last_sent_direction = self.direction

    # ---------- CMD_VEL CALLBACK ----------
    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = time.time()

        if self.manual_active:
            return  # ignore cmd_vel during manual override

        linear_x = msg.linear.x
        angular_z = msg.angular.z

        if angular_z > self.angular_threshold:
            new_dir = 'L'
        elif angular_z < -self.angular_threshold:
            new_dir = 'R'
        elif linear_x > self.linear_threshold:
            new_dir = 'F'
        elif linear_x < -self.linear_threshold:
            new_dir = 'B'
        else:
            new_dir = 'S'

        if new_dir != self.direction:
            self.direction = new_dir
            self.color = 'R'   # autonomous = RED
            self.stop_sent = False
            self.send()

    # ---------- MAIN LOOP ----------
    def loop(self):
        now = time.time()
        key = self.get_key()

        # ---------- KEYBOARD ----------
        if key:
            self.last_key_time = now
            self.manual_active = True
            self.color = 'G'   # manual = GREEN

            # Arrow keys → speed
            if key == '\x1b':
                if sys.stdin.read(1) == '[':
                    k = sys.stdin.read(1)
                    if k == 'A':
                        self.speed = min(200, self.speed + 10)
                        self.send()
                    elif k == 'B':
                        self.speed = max(100, self.speed - 10)
                        self.send()
                return

            # Direction keys
            if key in ('w', 'W'):
                self.direction = 'F'
            elif key in ('s', 'S'):
                self.direction = 'B'
            elif key in ('a', 'A'):
                self.direction = 'L'
            elif key in ('d', 'D'):
                self.direction = 'R'
            else:
                return

            self.stop_sent = False
            if self.direction != self.last_sent_direction:
                self.send()

        # ---------- MANUAL TIMEOUT ----------
        if self.manual_active and (now - self.last_key_time) > self.manual_timeout:
            self.manual_active = False
            self.direction = 'S'
            self.send()
            self.stop_sent = True

        # ---------- AUTONOMOUS TIMEOUT ----------
        if (
            not self.manual_active
            and not self.stop_sent
            and (now - self.last_cmd_time) > self.cmd_timeout
        ):
            self.direction = 'S'
            self.send()
            self.stop_sent = True

    def destroy_node(self):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_term)
        self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = KeyboardSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
