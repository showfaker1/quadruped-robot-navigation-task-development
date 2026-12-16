from launch import LaunchDescription
from launch_ros.actions import Node


NAMESPACE = "lite3_nav"
PARAMS = "/nav_runtime/nav2_runtime.yaml"
RAW_CMD = "/lite3_nav/controller_cmd"
LIMITED_CMD = "/lite3_nav/limited_cmd"


def generate_launch_description():
    nodes = [
        ("nav2_map_server", "map_server", []),
        ("nav2_planner", "planner_server", []),
        ("nav2_controller", "controller_server", [("cmd_vel", RAW_CMD)]),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_waypoint_follower", "waypoint_follower", []),
        ("nav2_velocity_smoother", "velocity_smoother",
         [("cmd_vel", RAW_CMD), ("cmd_vel_smoothed", LIMITED_CMD)]),
    ]
    actions = [
        Node(
            package=package, executable=name, name=name, namespace=NAMESPACE,
            parameters=[PARAMS], remappings=remaps, output="screen",
        )
        for package, name, remaps in nodes
    ]
    actions.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", namespace=NAMESPACE,
        parameters=[{
            "autostart": True,
            "node_names": [name for _, name, _ in nodes],
            "bond_timeout": 5.0,
        }],
        output="screen",
    ))
    return LaunchDescription(actions)
