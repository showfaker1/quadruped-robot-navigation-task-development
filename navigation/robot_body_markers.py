#!/usr/bin/env python3
"""Visualize the live map-aligned chassis pose as a simple quadruped."""
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class RobotBodyMarkers(Node):
    def __init__(self):
        super().__init__("waypoint_robot_body")
        self.publisher = self.create_publisher(MarkerArray, "/waypoints/robot_body", 5)
        self.subscription = self.create_subscription(
            MarkerArray, "/nav_readonly/markers", self.on_chassis, 5
        )

    def on_chassis(self, msg):
        chassis = next(
            (marker for marker in msg.markers
             if marker.ns == "nav_readonly" and marker.id == 2
             and marker.type == Marker.ARROW and marker.header.frame_id == "map"),
            None,
        )
        if chassis is None:
            return

        body = self.cubes(chassis, 1, (0.56, 0.28, 0.16), (0.10, 0.75, 0.92),
                          [Point(z=0.30)])
        head = self.cubes(chassis, 2, (0.17, 0.19, 0.19), (1.0, 0.62, 0.07),
                          [Point(x=0.31, z=0.32)])
        legs = self.cubes(
            chassis, 3, (0.09, 0.075, 0.24), (0.12, 0.33, 0.48),
            [Point(x=x, y=y, z=0.13) for x in (-0.21, 0.21) for y in (-0.165, 0.165)],
        )
        self.publisher.publish(MarkerArray(markers=[body, head, legs]))

    @staticmethod
    def cubes(chassis, marker_id, scale, color, points):
        marker = Marker()
        marker.header = chassis.header
        marker.ns = "robot_body"
        marker.id = marker_id
        marker.type = Marker.CUBE_LIST
        marker.pose = chassis.pose
        marker.pose.position.z = 0.0
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime = chassis.lifetime
        marker.points = points
        return marker


def main():
    rclpy.init()
    node = RobotBodyMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
