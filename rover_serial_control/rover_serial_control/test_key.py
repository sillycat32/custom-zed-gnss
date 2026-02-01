#!/usr/bin/env python3
 
import rclpy
from rclpy.node import Node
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
            port='/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066DFF3138504B3043031648-if02',      # adjust if needed
            baudrate=115200,
            timeout=0
        )
 
        # ---------- STATE ----------
        self.direction = 'S'
        self.last_sent_direction = None
        self.speed = 150
        self.color = 'G'             # default MANUAL
 
        self.last_key_time = 0.0
        self.stop_timeout = 0.075     # seconds
        self.stop_sent = True
 
        # ---------- TERMINAL ----------
        self.fd = sys.stdin.fileno()
        self.old_term = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)       # raw input, no echo
 
        # ---------- TIMER ----------
        self.timer = self.create_timer(0.01, self.loop)  # 50 Hz
 
        self.get_logger().info(
            "Hold WASD = move | Release = STOP | ↑↓ speed | M=Manual | N=Auto"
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
 
    def loop(self):
        now = time.time()
        key = self.get_key()
        moved = False
 
        # ---------- KEY HANDLING ----------
        if key:
            self.last_key_time = now
 
            # Arrow keys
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
                moved = True
            elif key in ('s', 'S'):
                self.direction = 'B'
                moved = True
            elif key in ('a', 'A'):
                self.direction = 'L'
                moved = True
            elif key in ('d', 'D'):
                self.direction = 'R'
                moved = True
 
            # Mode keys
            elif key in ('m', 'M'):
                self.color = 'G'
                self.send()
                return
            elif key in ('n', 'N'):
                self.color = 'Y'
                self.send()
                return
 
            if moved:
                self.stop_sent = False
                if self.direction != self.last_sent_direction:
                    self.send()
 
        # ---------- SEND STOP ONCE ----------
        if not self.stop_sent and (now - self.last_key_time) > self.stop_timeout:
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
