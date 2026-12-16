"""Passively publish selected UDP packets. This program NEVER sends UDP commands."""
import base64
import json
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .packet import is_expected_status


class Observer(Node):
    def __init__(self):
        super().__init__('lite3_passive_status')
        # Defaults describe the one tested setup; override for other robots.
        self.declare_parameter('source_ip', '192.168.1.120')
        self.declare_parameter('listen_address', '0.0.0.0')
        self.declare_parameter('listen_port', 43897)
        self.declare_parameter('publish_rate_hz', 1.0)
        self.source_ip = self.get_parameter('source_ip').value
        address = self.get_parameter('listen_address').value
        port = self.get_parameter('listen_port').value
        hz = float(self.get_parameter('publish_rate_hz').value)
        socket.inet_pton(socket.AF_INET, self.source_ip)
        socket.inet_pton(socket.AF_INET, address)
        if not 1 <= port <= 65535 or not 0.1 <= hz <= 20.0:
            raise ValueError('listen_port must be 1..65535; publish_rate_hz must be 0.1..20')
        self.period = 1.0 / hz
        self.next_publish = 0.0
        self.accepted = 0
        self.publisher = self.create_publisher(String, '/lite3/status_packet_raw', 10)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # Do not set SO_REUSEADDR: fail clearly if another bridge owns this port.
            self.sock.bind((address, port))
            self.sock.setblocking(False)
        except Exception:
            self.sock.close()
            raise
        self.timer = self.create_timer(0.02, self.poll)
        self.get_logger().info(f'Passive receive on {address}:{port}; source filter {self.source_ip}; publish <= {hz} Hz')

    def poll(self):
        # Bound work per callback so that ROS remains responsive at high packet rates.
        for _ in range(256):
            try:
                data, addr = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            if addr[0] != self.source_ip or not is_expected_status(data):
                continue
            self.accepted += 1
            now = time.monotonic()
            if now < self.next_publish:
                continue
            self.next_publish = now + self.period
            msg = String()
            msg.data = json.dumps({
                'source_ip': addr[0], 'source_port': addr[1], 'packet_bytes': len(data),
                'message_id_hex': '0x0901', 'header_words': [2305, 208, 1],
                'basic_state_reference_only': struct.unpack_from('<i', data, 12)[0],
                'matched_packets_since_start': self.accepted,
                'received_unix_time': time.time(), 'packet_base64': base64.b64encode(data).decode('ascii'),
            }, separators=(',', ':'))
            self.publisher.publish(msg)

    def destroy_node(self):
        self.sock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Observer()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
