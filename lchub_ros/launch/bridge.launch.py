import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description() -> LaunchDescription:
    default_params = get_package_share_directory("lchub_ros") + "/config/bridge.params.yaml"
    params_file = LaunchConfiguration("params_file")
    default_port = "COM3" if os.name == "nt" else "/dev/ttyACM0"
    executable = "lchub_bridge.bat" if os.name == "nt" else "lchub_bridge"
    prefix = "cmd /c" if os.name == "nt" else None
    port = LaunchConfiguration("port")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Path to the parameter file for lchub_bridge.",
        ),
        DeclareLaunchArgument(
            "port",
            default_value=default_port,
            description="Serial port name. Examples: COM3 on Windows, /dev/ttyACM0 on Linux.",
        ),
        Node(
            package="lchub_ros",
            executable=executable,
            name="lchub_bridge",
            output="screen",
            prefix=prefix,
            parameters=[params_file, {"port": port}],
        ),
    ])
