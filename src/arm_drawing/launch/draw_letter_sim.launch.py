"""Launch the MoveIt mock demo and draw one letter in RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node\nfrom launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    moveit_share = get_package_share_directory("bt5_urdf_moveit_config")
    demo_launch = os.path.join(moveit_share, "launch", "demo.launch.py")

    letter_arg = DeclareLaunchArgument(
        "letter",
        default_value="LETTER_Y",
        description="Single capital letter to draw: Y, M, J, S or H",
    )

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(demo_launch)
    )

    drawing_node = Node(
        package="arm_drawing",
        executable="draw_letter_sim",
        name="letter_drawing_simulation",
        output="screen",
        parameters=[{"letter": ParameterValue(LaunchConfiguration("letter"), value_type=str)}],
    )

    # Let robot_state_publisher, ros2_control and move_group start first.
    delayed_drawing = TimerAction(period=8.0, actions=[drawing_node])
    return LaunchDescription([letter_arg, moveit, delayed_drawing])
