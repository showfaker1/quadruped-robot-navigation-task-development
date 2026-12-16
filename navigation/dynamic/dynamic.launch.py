"""Combined launch entry. Leaves the base navigation launch file unchanged."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, EmitEvent
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(cmd=["python3", "-B", "-u", "/nav_runtime/ground_filter.py"],
                       output="screen", additional_env={"OPENBLAS_NUM_THREADS":"1"},
                       on_exit=[EmitEvent(event=Shutdown(reason="Global ground filter exited"))]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            "/nav_runtime/nav2_runtime.launch.py")),
    ])
