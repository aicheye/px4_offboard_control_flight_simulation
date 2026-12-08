import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_gz_tf2_node():
    return Node(
        package="gz_tf2",
        executable="gz_ground_truth",
        name="gazebo_ground_truth_node",
        output="screen",
    )


def make_flight_manager_node():
    return Node(
        package="px4_flight_manager",
        executable="flight_manager",
        name="px4_flight_manager_node",
        output="screen",
        parameters=[LaunchConfiguration("flight_manager_params_file")],
    )


def make_controller_node():
    return Node(
        package="flight_controller",
        executable="diff_drive_controller",
        name="diff_drive_controller_node",
        output="screen",
        parameters=[LaunchConfiguration("controller_params_file")],
    )


def make_rviz_node():
    return Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )


def launch_setup(context, *args, **kwargs):
    ensure_sim_ready_script = os.path.join(
        get_package_share_directory("px4_flight_manager"),
        "scripts",
        "ensure_sim_ready.sh",
    )

    nodes = [
        make_gz_tf2_node(),
        make_flight_manager_node(),
        make_controller_node(),
        make_rviz_node(),
    ]

    if LaunchConfiguration("auto_start_sim").perform(context) != "true":
        return nodes

    ensure_sim_ready = ExecuteProcess(
        cmd=["bash", ensure_sim_ready_script],
        name="ensure_sim_ready",
        output="screen",
    )

    def after_sim_ready(event, event_context):
        if event.returncode != 0:
            return [
                LogInfo(
                    msg=(
                        "ensure_sim_ready.sh failed (see output above). "
                        "Not starting gz_tf2/flight manager/controller/RViz2."
                    )
                )
            ]
        return nodes

    start_after_ready = RegisterEventHandler(
        OnProcessExit(target_action=ensure_sim_ready, on_exit=after_sim_ready)
    )

    return [ensure_sim_ready, start_after_ready]


def generate_launch_description():
    default_rviz_config = os.path.join(
        get_package_share_directory("flight_controller"), "config", "config.rviz"
    )
    default_flight_manager_params = os.path.expanduser(
        "~/px4_flight_manager_params.yaml"
    )
    default_controller_params = os.path.expanduser(
        "~/diff_drive_controller_params.yaml"
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description=(
            "Launch RViz2 alongside the flight manager/controller "
            "using config/config.rviz."
        ),
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz_config,
        description="RViz2 config file to use when use_rviz is true.",
    )
    auto_start_sim_arg = DeclareLaunchArgument(
        "auto_start_sim",
        default_value="true",
        description=(
            "Check whether PX4 SITL/Gazebo/MicroXRCEAgent are running and start "
            "them if not, then wait for them to be ready before starting the "
            "flight manager, controller, and RViz2. Set false if you are "
            "driving the simulator yourself."
        ),
    )
    flight_manager_params_arg = DeclareLaunchArgument(
        "flight_manager_params_file",
        default_value=default_flight_manager_params,
        description="YAML parameters file for px4_flight_manager_node.",
    )
    controller_params_arg = DeclareLaunchArgument(
        "controller_params_file",
        default_value=default_controller_params,
        description="YAML parameters file for diff_drive_controller_node.",
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            rviz_config_arg,
            auto_start_sim_arg,
            flight_manager_params_arg,
            controller_params_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
