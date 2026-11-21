"""Publish the robot TF tree.

Loads the official 2026 sentry description (`urdf/sentry_2026_full.urdf`, the
full CAD assembly with four mecanum wheels and the four-axis gimbal).
`.xacro` files given through `robot_description_file` are expanded here, plain
`.urdf` files are read as-is.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def launch_setup(context: LaunchContext):
    description_share = get_package_share_directory("sentry_description")
    override = context.launch_configurations.get("robot_description_file", "")

    if override:
        urdf_path = override
    else:
        urdf_path = os.path.join(
            description_share, "urdf", "sentry_2026_full.urdf")

    if urdf_path.endswith((".xacro", ".urdf.xacro")):
        robot_description = xacro.process_file(urdf_path).toxml()
    else:
        with open(urdf_path, "r", encoding="utf-8") as f:
            robot_description = f.read()

    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("description_params_file")
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={"use_sim_time": LaunchConfiguration("use_sim_time")},
            convert_types=True,
        ),
        allow_substs=True,
    )

    return [
        GroupAction(
            [
                Node(
                    package="joint_state_publisher",
                    executable="joint_state_publisher",
                    name="joint_state_publisher",
                    output="screen",
                    respawn=LaunchConfiguration("use_respawn"),
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
                    # 实车由 usb_bridge 发 /joint_states；只有纯模型预览才用静态 publisher
                    condition=IfCondition(
                        LaunchConfiguration("use_joint_state_publisher")),
                ),
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    name="robot_state_publisher",
                    output="screen",
                    respawn=LaunchConfiguration("use_respawn"),
                    respawn_delay=2.0,
                    parameters=[configured_params, {"robot_description": robot_description}],
                    arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
                ),
                Node(
                    condition=IfCondition(LaunchConfiguration("use_rviz")),
                    package="rviz2",
                    executable="rviz2",
                    name="robot_model_rviz",
                    output="screen",
                    arguments=["-d", LaunchConfiguration("rviz_config_file")],
                ),
            ]
        ),
    ]


def generate_launch_description():
    description_share = get_package_share_directory("sentry_description")
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "robot_description_file",
            default_value="",
            description="Explicit URDF/xacro path; overrides the bundled 2026 description",
        ),
        DeclareLaunchArgument(
            "description_params_file",
            default_value=os.path.join(description_share, "config", "robot_state_publisher.yaml"),
        ),
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=os.path.join(description_share, "rviz", "sentry_description.rviz"),
        ),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_joint_state_publisher", default_value="true",
                              description="Publish default joint states (disable on the real robot)"),
        DeclareLaunchArgument("use_respawn", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="info"),
        OpaqueFunction(function=launch_setup),
    ])
