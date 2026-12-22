#!/usr/bin/env python3
"""Tes kirim data ke STM32: tiap tombol Xbox ditekan, LED PC13 kedip sebentar.

Tanpa ubah firmware STM32. Caranya: pas tombol ditekan, kirim 'T,1600'
selama BLINK_SEC (LED nyala), lalu balik ke 'T,1500' (LED mati).
Data dikirim terus 20 Hz supaya failsafe 500 ms di STM32 tidak aktif.

Jalankan:
  ros2 run joy joy_node
  python3 test_blink.py
  python3 test_blink.py --ros-args -p serial_port:=/dev/ttyUSB1
"""
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import serial


class BlinkTestNode(Node):
    def __init__(self):
        super().__init__('blink_test_node')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('blink_sec', 0.15)
        self.declare_parameter('blink_us', 1600)   # nilai selain 1500 -> LED nyala
        self.declare_parameter('dpad_axes', [6, 7])  # D-pad dihitung sebagai tombol

        self.blink_sec = float(self.get_parameter('blink_sec').value)
        self.blink_us = int(self.get_parameter('blink_us').value)
        self.dpad_axes = list(self.get_parameter('dpad_axes').value)
        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value

        self._prev = {}
        self._blink_until = 0.0
        self._serial = None
        try:
            self._serial = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Connected to serial {port} at {baud} baud')
        except serial.SerialException as exc:
            self.get_logger().error(f'Gagal buka {port}: {exc}. Tidak ada data yang terkirim!')

        self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        self.create_timer(0.05, self._tick)  # 20 Hz
        self.get_logger().info('Siap. Tekan tombol apa saja -> LED STM32 kedip.')

    def _rise(self, name, now):
        was = self._prev.get(name, 0)
        self._prev[name] = now
        return bool(now and not was)

    def joy_callback(self, msg: Joy):
        pressed = []
        for i, b in enumerate(msg.buttons):
            if self._rise(f'b{i}', 1 if b else 0):
                pressed.append(f'tombol {i}')
        for a in self.dpad_axes:
            if 0 <= a < len(msg.axes):
                if self._rise(f'a{a}', 1 if abs(msg.axes[a]) > 0.5 else 0):
                    pressed.append(f'dpad axis {a}')
        if pressed:
            self._blink_until = time.monotonic() + self.blink_sec
            self.get_logger().info(f'{", ".join(pressed)} -> kedip')

    def _tick(self):
        pulse = self.blink_us if time.monotonic() < self._blink_until else 1500
        if self._serial is None or not self._serial.is_open:
            return
        try:
            self._serial.write(f'T,{pulse}\n'.encode('utf-8'))
        except serial.SerialException as exc:
            self.get_logger().error(f'Serial write failed: {exc}')

    def destroy_node(self):
        if self._serial is not None and self._serial.is_open:
            for _ in range(5):
                self._serial.write(b'T,1500\n')
                time.sleep(0.05)
            self._serial.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BlinkTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()