"""Display an ordered route saved by record_waypoints.py in RViz."""
import argparse
import json
from pathlib import Path

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


class WaypointMarkers(Node):
    def __init__(self, route_path, topic="/waypoints/markers"):
        super().__init__("lite3_waypoint_markers")
        self.route_path = route_path
        self.publisher = self.create_publisher(
            MarkerArray, topic,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(0.5, self.show_route)

    def show_route(self):
        try:
            route = json.loads(self.route_path.read_text())
        except (OSError, ValueError):
            return
        if route["frame_id"] != "map":
            return

        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = "map"
        points = self.marker(Marker.SPHERE_LIST, 0)
        points.scale.x = points.scale.y = points.scale.z = 0.17
        markers = [clear, points]
        for index, waypoint in enumerate(route["waypoints"], start=1):
            x, y = waypoint["x"], waypoint["y"]
            points.points.append(Point(x=x, y=y, z=0.13))
            label = self.marker(Marker.TEXT_VIEW_FACING, index)
            label.pose.position = Point(x=x + 0.19, y=y, z=0.22)
            label.scale.z = 0.21
            label.text = str(index)
            markers.append(label)
        self.publisher.publish(MarkerArray(markers=markers))

    def marker(self, kind, marker_id):
        marker = Marker(type=kind, id=marker_id, ns="saved_waypoints")
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (1.0, 0.12, 0.65, 1.0)
        return marker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path)
    parser.add_argument("--topic", default="/waypoints/markers")
    args = parser.parse_args()
    rclpy.init()
    node = WaypointMarkers(args.route, args.topic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
