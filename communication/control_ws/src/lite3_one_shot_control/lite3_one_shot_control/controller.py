"""One-shot service prototype; no command on startup or shutdown."""
import json
import socket
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from .logic import Gate

class Controller(Node):
    def __init__(self):
        super().__init__('lite3_one_shot_controller')
        self.declare_parameter('robot_ip', '')
        self.declare_parameter('command_port', 0)
        self.declare_parameter('dry_run', True)
        self.declare_parameter('observation_timeout_sec', 2.0)
        robot_ip = self.get_parameter('robot_ip').value
        port = self.get_parameter('command_port').value
        dry = self.get_parameter('dry_run').value
        timeout = self.get_parameter('observation_timeout_sec').value
        if not isinstance(dry, bool): raise ValueError('dry_run must be boolean')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if not dry else None
        try:
            self.gate = Gate(robot_ip, port, dry_run=dry, send=self.sock.sendto if self.sock else None, timeout=float(timeout))
        except Exception:
            if self.sock: self.sock.close()
            raise
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.sub = self.create_subscription(String, '/lite3/status_packet_raw', self.on_status, qos)
        self.stand_srv = self.create_service(Trigger, '/lite3_one_shot/stand', self.stand)
        self.lie_srv = self.create_service(Trigger, '/lite3_one_shot/lie', self.lie)
        self.get_logger().warn('Prototype ready; dry_run=%s; no startup command; status is not a safety interlock' % dry)
    def on_status(self, message):
        try: data = json.loads(message.data)
        except (ValueError, TypeError):
            self.gate.observation = None
            return
        self.gate.observe(data, time.monotonic(), time.time())
    def reply(self, goal, response):
        response.success, response.message = self.gate.request(goal, time.monotonic(), time.time())
        return response
    def stand(self, request, response): return self.reply('stand', response)
    def lie(self, request, response): return self.reply('lie', response)
    def destroy_node(self):
        if self.sock: self.sock.close()
        return super().destroy_node()
def main(args=None):
    rclpy.init(args=args); node = None
    try:
        node = Controller(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
