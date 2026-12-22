import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    moveit_pkg_share = get_package_share_directory("bt5_urdf_moveit_config")

    port = LaunchConfiguration("port")
    baud = LaunchConfiguration("baud")

    demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg_share, "launch", "demo.launch.py")
        ),
    )

    serial_bridge = Node(
        package="arm_serial",
        executable="serial_bridge",
        name="serial_bridge",
        output="screen",
        parameters=[
            {
                "port": port,
                "baud": baud,
                "rate_hz": 25.0,
                "deadband_deg": 0.5,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value="/dev/ttyACM0",
                description="Serial device path for Arduino Uno.",
            ),
            DeclareLaunchArgument(
                "baud",
                default_value="115200",
                description="Serial baud rate.",
            ),
            demo_launch,
            serial_bridge,
        ]
    )
