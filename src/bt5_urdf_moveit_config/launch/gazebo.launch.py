import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bt5_urdf_share = get_package_share_directory("bt5_urdf")
    moveit_pkg_share = get_package_share_directory("bt5_urdf_moveit_config")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    default_world = os.path.join(bt5_urdf_share, "worlds", "bt5_world.sdf")
    default_xacro = os.path.join(moveit_pkg_share, "config", "urdf_new.urdf.xacro")
    default_initial = os.path.join(moveit_pkg_share, "config", "initial_positions.yaml")

    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")

    gz_args = PythonExpression(
        ["'-r ' + '", world, "' if '", gui, "'.lower() == 'true' else '-s -r --headless-rendering ' + '", world, "'"]
    )

    # Ensure Gazebo Harmonic finds package://bt5_urdf/meshes/*.STL
    set_gz_resource_path = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.dirname(bt5_urdf_share),
    )

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            default_xacro,
            " ",
            "use_gazebo:=true",
            " ",
            "initial_positions_file:=",
            default_initial,
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": gz_args,
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "bt5_arm",
            "-topic", "robot_description",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.0",
        ],
        output="screen",
    )

    load_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    load_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Full path to the Gazebo Harmonic SDF world file.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Launch Gazebo GUI.",
            ),
            set_gz_resource_path,
            gz_sim,
            clock_bridge,
            robot_state_publisher,
            spawn_entity,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=spawn_entity,
                    on_exit=[load_jsb],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=load_jsb,
                    on_exit=[load_arm_controller],
                )
            ),
        ]
    )
