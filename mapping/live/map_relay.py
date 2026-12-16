#!/usr/bin/env python3
"""Cache only maps received during this process; never invent a map."""
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2

class MapRelay(Node):
    def __init__(self):
        super().__init__('lightning_map_relay')
        source_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        cache_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(PointCloud2, '/lightning/global_map_cached', cache_qos)
        self.subscription = self.create_subscription(PointCloud2, '/lightning/global_map', self.on_map, source_qos)
        ready = os.environ.get('WLR_RELAY_READY')
        if ready:
            Path(ready).write_text('ready\n')
        self.get_logger().info('Map cache ready; waiting for a real map from this run.')

    def on_map(self, msg):
        self.publisher.publish(msg)
        self.get_logger().info('Cached received map: %d points' % (msg.width * msg.height))

def main():
    rclpy.init()
    node = MapRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
