"""Complete real-robot startup matching the competition desktop script."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import ReplaceString, RewrittenYaml


def include(package, filename, arguments=None, condition=None):
    path = os.path.join(get_package_share_directory(package), "launch", filename)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def visualization_nodes(context, nav_share):
    mode = LaunchConfiguration("visualization").perform(context)
    if mode not in ("rviz", "headless", "foxglove"):
        raise ValueError("visualization must be rviz, headless, or foxglove")

    # Preserve use_rviz:=false from the previous startup command.
    if mode == "rviz" and LaunchConfiguration("use_rviz").perform(context).lower() in (
        "false", "0", "no", "off",
    ):
        mode = "headless"

    if mode == "rviz":
        return [Node(
            package="rviz2", executable="rviz2", name="rviz2", output="screen",
            arguments=["-d", os.path.join(nav_share, "rviz", "nav2_compact_view.rviz")],
        )]
    if mode == "foxglove":
        # Resolve the package before any hardware starts, so a missing bridge
        # does not leave a partially running real-robot launch.
        from ament_index_python.packages import PackageNotFoundError

        try:
            get_package_share_directory("foxglove_bridge")
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "Foxglove mode requires ros-jazzy-foxglove-bridge "
                "(sudo apt install ros-jazzy-foxglove-bridge)"
            ) from exc
        return [Node(
            package="foxglove_bridge", executable="foxglove_bridge",
            name="foxglove_bridge", output="screen",
            parameters=[{
                "address": LaunchConfiguration("foxglove_address"),
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
            }],
        )]
    return []


def generate_launch_description():
    nav_share = get_package_share_directory("pb2025_nav_bringup")
    decision_share = get_package_share_directory("sentry_decision")
    params_file = os.path.join(nav_share, "config", "reality", "nav2_params.yaml")
    # Preserve the old bringup's root-namespace substitution for costmap topics.
    resolved_params = ReplaceString(
        source_file=params_file, replacements={"<robot_namespace>": ""}
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=resolved_params, root_key="",
            param_rewrites={"use_sim_time": use_sim_time, "autostart": autostart},
            convert_types=True,
        ), allow_substs=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument(
            "chassis_transport",
            default_value="usb",
            choices=["usb", "udp"],
            description="Chassis command transport: USB CDC bridge or legacy UDP",
        ),
        DeclareLaunchArgument(
            "slam",
            default_value="false",
            description="true = real-time mapping + Nav2 (collect a prior map); false = GICP localization + Nav2",
        ),
        DeclareLaunchArgument(
            "enable_motion",
            default_value="false",
            description="Allow /cmd_vel to drive the chassis over USB (safety gate)",
        ),
        DeclareLaunchArgument(
            "auto_lift_roll",
            default_value="false",
            description="起栈时若 roll 未抬起，自动发送一次抬起请求（只在未抬起时发）",
        ),
        DeclareLaunchArgument(
            "auto_nav_ready",
            default_value="false",
            description="起栈自动就绪：抬 roll → 大 yaw 摆到 +90° → 切模式 4（导航前全自动）",
        ),
        DeclareLaunchArgument(
            "dry_run",
            default_value="false",
            description="干跑：底盘平移量不下发（云台照常），用于不动车录包验证控制量",
        ),
        DeclareLaunchArgument(
            "nav_mode",
            default_value="4",
            description="auto_nav_ready 就绪后进入的主机模式：3=HOLD(哨兵，小陀螺+扫描)，4=CRUISE(只平移)",
        ),
        DeclareLaunchArgument(
            "gimbal_spin_rate",
            default_value="3.14",
            description="CRUISE/HOLD 下大 yaw 绕世界 yaw 的扫描角速度，rad/s（物理逆时针为正；3.14=180°/s，2 s/圈，与北极熊默认一致）",
        ),
        DeclareLaunchArgument("host_mode", default_value="1",
                              description="初始主机模式：1=FOLLOW, 4=CRUISE, 5=TUNNEL, 6=TUNNEL_ALIGN"),
        DeclareLaunchArgument(
            "auto_tunnel_align",
            default_value="false",
            description="TUNNEL_ALIGN(6) 下靠近洞口时自动把底盘正向对准洞轴（新图需重新标定隧道后再启用）",
        ),
        DeclareLaunchArgument("tunnel_align_map", default_value="lab_new_1224",
                              description="tunnel_auto_align 使用的 map_profiles 地图名"),
        DeclareLaunchArgument("wz_gain", default_value="0.80"),
        DeclareLaunchArgument("speed_scale", default_value="1.7"),
        DeclareLaunchArgument("max_vx", default_value="1.4"),
        DeclareLaunchArgument("max_vy", default_value="1.2"),
        DeclareLaunchArgument("max_wz", default_value="1.3"),
        DeclareLaunchArgument(
            "enable_decision",
            default_value="true",
            description="Start sentry_decision auto-navigation. Set false for manual / replay tuning",
        ),
        DeclareLaunchArgument(
            "enable_referee",
            default_value="true",
            description="Start referee_serial_bridge. Set false when its device collides with the chassis CDC",
        ),
        DeclareLaunchArgument(
            "visualization",
            default_value="rviz",
            description="Visualization backend: rviz, foxglove, or headless",
        ),
        DeclareLaunchArgument(
            "use_wheel_fusion",
            default_value="false",
            description=(
                "Publish odom->base_footprint from wheel_odom_fusion (50 Hz wheel "
                "prediction + LIO correction) instead of sensor_scan_generation"
            ),
        ),
        # Kept for compatibility with the previous entry point. Set
        # visualization:=headless or visualization:=foxglove for other modes.
        DeclareLaunchArgument("use_rviz", default_value="true"),
        # Listen on all interfaces so a Foxglove client on another machine can
        # connect through the robot's LAN address. Override this with
        # foxglove_address:=127.0.0.1 for local-only access.
        DeclareLaunchArgument("foxglove_address", default_value="0.0.0.0"),
        DeclareLaunchArgument("foxglove_port", default_value="8765"),
        DeclareLaunchArgument("udp_port", default_value="19002"),
        DeclareLaunchArgument("referee_device", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(nav_share, "map", "reality", "lab.yaml"),
            description="2D occupancy map for map_server and the costmap static layer",
        ),
        DeclareLaunchArgument(
            "prior_pcd_file",
            default_value=os.path.join(nav_share, "pcd", "reality", "lab.pcd"),
            description="Prior PCD used by small_gicp for relocalization",
        ),
        OpaqueFunction(function=visualization_nodes, args=[nav_share]),
        # Keep the description RViz disabled without overwriting this
        # bringup's own use_rviz launch configuration.
        GroupAction(
            actions=[
                include("sentry_description", "description.launch.py", {
                    "use_sim_time": use_sim_time,
                    "use_rviz": "false",
                    # 实车关节角度来自 usb_bridge（/joint_states）
                    "use_joint_state_publisher": "false",
                }),
            ],
            scoped=True,
        ),
        include("sentry_hardware", "lidar.launch.py", {"frame_id": "front_mid360"}),
        include("usb_bridge", "usb_bridge.launch.py", {
            "enable_motion": LaunchConfiguration("enable_motion"),
            "auto_lift_roll": LaunchConfiguration("auto_lift_roll"),
            "auto_nav_ready": LaunchConfiguration("auto_nav_ready"),
            "host_mode": LaunchConfiguration("host_mode"),
            "nav_mode": LaunchConfiguration("nav_mode"),
            "dry_run": LaunchConfiguration("dry_run"),
            "gimbal_spin_rate": LaunchConfiguration("gimbal_spin_rate"),
            "wz_gain": LaunchConfiguration("wz_gain"),
            "speed_scale": LaunchConfiguration("speed_scale"),
            "max_vx": LaunchConfiguration("max_vx"),
            "max_vy": LaunchConfiguration("max_vy"),
            "max_wz": LaunchConfiguration("max_wz"),
        }, condition=LaunchConfigurationEquals("chassis_transport", "usb")),
        # 定位安全监督（对齐东北大学 TDT 的"失败可检测、输出有界"）：
        # localization/gicp 处于 OBS_WEAK/DEGRADED 超过 2 s 就取消导航目标并停车。
        Node(package="sentry_safety", executable="localization_supervisor",
             name="localization_supervisor", output="screen",
             parameters=[{"hold_s": 2.0, "enabled": True}]),
        # 洞口自动对准：仅 TUNNEL_ALIGN(6) 且靠近洞口时接管 /tunnel_cmd_vel 旋转底盘
        Node(package="sentry_bringup", executable="tunnel_auto_align.py",
             name="tunnel_auto_align", output="screen",
             condition=IfCondition(LaunchConfiguration("auto_tunnel_align")),
             parameters=[{
                 "enabled": True,
                 "map_name": LaunchConfiguration("tunnel_align_map"),
                 "config_file": os.path.join(
                     get_package_share_directory("sentry_bringup"),
                     "config", "tunnel_points.yaml"),
             }]),
        # 遥控接管守卫：遥控上电立即停掉整套导航栈，之后不自动恢复（安全策略）
        Node(package="sentry_safety", executable="rc_takeover_guard",
             name="rc_takeover_guard", output="screen",
             parameters=[{"stop_script": os.path.expanduser(
                 "~/2026_new_sentry/ros_ws/tools/kill_nav_stack.sh")}]),
        Node(package="rclcpp_components", executable="component_container_isolated",
             name="nav2_container", output="screen",
             parameters=[configured_params, {"autostart": autostart}]),
        # One entry, two modes.  slam:=false matches the prior PCD with GICP and
        # takes the 2D map from map_server; slam:=true builds both from the live
        # lidar and keeps Nav2 running so the venue can be driven through goals.
        include("sentry_localization", "localization.launch.py", {
            "map": LaunchConfiguration("map"),
            "prior_pcd_file": LaunchConfiguration("prior_pcd_file"),
        }, condition=UnlessCondition(LaunchConfiguration("slam"))),
        include("sentry_localization", "mapping.launch.py", {
            "nav2_params_file": resolved_params,
            "use_sim_time": use_sim_time,
            "autostart": autostart,
        }, condition=IfCondition(LaunchConfiguration("slam"))),
        include("pb2025_nav_bringup", "navigation_launch.py", {
            "params_file": resolved_params, "use_sim_time": use_sim_time,
            "autostart": autostart, "use_composition": "True",
            "container_name": "nav2_container",
            "use_wheel_fusion": LaunchConfiguration("use_wheel_fusion"),
        }),
        include("pb2025_nav_bringup", "joy_teleop_launch.py", {
            "joy_config_file": resolved_params, "use_sim_time": use_sim_time,
        }),
        # The desktop script starts these three processes three seconds after navigation.
        TimerAction(period=3.0, actions=[
            Node(package="extra_cmd", executable="cmd_vel_to_udp", name="cmd_vel_to_udp",
                 output="screen", condition=LaunchConfigurationEquals(
                     "chassis_transport", "udp"),
                 parameters=[{"udp_ip": "0.0.0.0",
                              "udp_port": LaunchConfiguration("udp_port")}]),
            Node(package="referee_serial_bridge", executable="referee_serial_bridge_node",
                 name="referee_serial_bridge", output="screen",
                 parameters=[{"device": LaunchConfiguration("referee_device")}],
                 condition=IfCondition(LaunchConfiguration("enable_referee"))),
            include("sentry_decision", "sentry_decision_launch.py", {
                "params_file": os.path.join(decision_share, "config", "sentry_decision_params.yaml"),
            }, condition=IfCondition(LaunchConfiguration("enable_decision"))),
        ]),
    ])
