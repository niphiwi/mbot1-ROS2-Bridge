#!/usr/bin/env python3
"""
ROS2 Node: Raspberry Pi <-> mBot1 Bridge
Protocol from https://github.com/xeecos/python-for-mbot

Dependencies:
  pip install pyserial

ROS2 topics:
  Subscribed:  /cmd_vel    (geometry_msgs/Twist)
  Published:   /ultrasonic (std_msgs/Float32)
"""

import struct
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32

# Makeblock mBot1 protocol constants

HEADER_1      = 0xFF
HEADER_2      = 0x55

PORT_MOTOR_L  = 0x09   # motor M1 left
PORT_MOTOR_R  = 0x0A   # motor M2 right
PORT_ULTRASOC = 0x01   # ultrasonic sensor (at port 1 of the mBot)

DEV_MOTOR     = 0x0A
DEV_MOVE      = 0x05
DEV_ULTRASOC  = 0x01

ACTION_GET    = 0x01
ACTION_RUN    = 0x02


def build_move_cmd(speed_l: int, speed_r: int) -> bytearray:
    speed_l = max(-255, min(255, speed_l))
    speed_r = max(-255, min(255, speed_r))
    l = struct.pack('<h', -speed_l)
    r = struct.pack('<h',  speed_r)
    return bytearray([0xff, 0x55, 0x07, 0x00, ACTION_RUN, DEV_MOVE,
                      l[0], l[1], r[0], r[1]])


def build_sensor_req(ext_id: int, port: int) -> bytearray:
    return bytearray([0xff, 0x55, 0x04, ext_id, ACTION_GET, DEV_ULTRASOC, port])


# ros2 node
class MBotBridgeNode(Node):

    SERIAL_PORT     = '/dev/ttyUSB0'
    BAUD_RATE       = 115200
    WHEEL_SPEED_MAX = 200   # scaling factor for cmd_vel to PWM

    def __init__(self):
        super().__init__('mbot_bridge')

        try:
            self.ser = serial.Serial(self.SERIAL_PORT, self.BAUD_RATE, timeout=0.1)
            self.get_logger().info(f'Connected to mBot1 on {self.SERIAL_PORT}')
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}')
            raise

        self.ultra_pub = self.create_publisher(Float32, '/ultrasonic', 10)
        self.cmd_sub   = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        # sensor query every 200 ms
        self._ext_id = 0x01
        self.create_timer(0.2, self.request_sensor)

        # Serial buffer reading in background
        self._buf = bytearray()
        self._read_thread = threading.Thread(target=self._serial_reader, daemon=True)
        self._read_thread.start()

        self.get_logger().info('mBot bridge node started.')

    # cmd_vel callback: convert linear/angular to left/right wheel speeds and send to mBot
    def cmd_vel_callback(self, msg: Twist):
        linear  = msg.linear.x
        angular = msg.angular.z
        speed_l = int((linear - angular) * self.WHEEL_SPEED_MAX)
        speed_r = int((linear + angular) * self.WHEEL_SPEED_MAX)
        self.ser.write(build_move_cmd(speed_l, speed_r))

    # request ultrasonic sensor reading from mBot
    def request_sensor(self):
        self.ser.write(build_sensor_req(self._ext_id, PORT_ULTRASOC))

    # serial reader thread: read from serial port, parse packets, and publish ultrasonic readings
    def _serial_reader(self):
        while rclpy.ok():
            try:
                self._buf += self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                break

            while len(self._buf) >= 2:
                # wait for header FF 55
                if not (self._buf[0] == 0xFF and self._buf[1] == 0x55):
                    self._buf = self._buf[1:]
                    continue

                # wait for terminator 0D 0A
                end = self._buf.find(bytes([0x0D, 0x0A]))
                if end == -1:
                    break

                packet = self._buf[2:end]
                self._buf = self._buf[end+2:]
                self._parse_packet(packet)

    def _parse_packet(self, packet: bytearray):
        if len(packet) < 2:
            return
        type_ = packet[1]
        data  = packet[2:]

        if type_ == 2 and len(data) >= 4:   # Float
            distance = struct.unpack('<f', bytes(data[:4]))[0]
            msg = Float32()
            msg.data = distance
            self.ultra_pub.publish(msg)
            self.get_logger().debug(f'distance: {distance:.2f} cm')

    def destroy_node(self):
        if self.ser.is_open:
            self.ser.write(build_move_cmd(0, 0))
            time.sleep(0.05)
            self.ser.close()
        super().destroy_node()


# entry point
def main(args=None):
    rclpy.init(args=args)
    node = MBotBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()