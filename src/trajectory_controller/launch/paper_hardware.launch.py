"""Launch the complete inactive cascade and exactly one independent guard."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Keep the ROBOTIS bringup separate; explicit /paper_tracking/start is required."""
    config = os.path.join(
        get_package_share_directory("trajectory_controller"), "config", "burger_dynamic.yaml"
    )
    common = {
        "use_sim_time": False,
        "stamped_cmd_vel": ParameterValue(LaunchConfiguration("stamped_cmd_vel"), value_type=bool),
    }
    guard = Node(
        package="trajectory_controller",
        executable="command_guard",
        name="command_guard",
        output="screen",
        parameters=[LaunchConfiguration("params_file"), common],
    )
    tracker = Node(
        package="trajectory_controller",
        executable="paper_tracking",
        name="paper_tracking",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            common,
            {
                "trajectory": LaunchConfiguration("trajectory"),
                "disturbance": LaunchConfiguration("disturbance"),
            },
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=config),
            DeclareLaunchArgument(
                "trajectory", default_value="circle", choices=["circle", "eight"]
            ),
            DeclareLaunchArgument(
                "stamped_cmd_vel", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "visualization", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "disturbance", default_value="none", choices=["none", "linear", "angular", "both"]
            ),
            guard,
            tracker,
            Node(
                package="trajectory_controller",
                executable="cascade_paths",
                name="cascade_paths",
                output="screen",
                condition=IfCondition(LaunchConfiguration("visualization")),
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=guard,
                    on_exit=[EmitEvent(event=Shutdown(reason="command_guard termine"))],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=tracker,
                    on_exit=[EmitEvent(event=Shutdown(reason="paper_tracking termine"))],
                )
            ),
        ]
    )
