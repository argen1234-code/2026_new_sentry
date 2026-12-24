"""Complete localization/navigation workflow entry: reset MCU, start stack,
wait CRUISE, check/anchor TF, record bag, send out/back goals."""

import os
import shlex
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _run(context):
    ws = os.path.expanduser("~/2026_new_sentry/ros_ws")
    run = LaunchConfiguration("run").perform(context).strip() or "loc_run"
    nav_mode = LaunchConfiguration("nav_mode").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    prior_pcd = LaunchConfiguration("prior_pcd_file").perform(context)
    gx = LaunchConfiguration("gx").perform(context)
    gy = LaunchConfiguration("gy").perform(context)
    bx = LaunchConfiguration("bx").perform(context)
    by = LaunchConfiguration("by").perform(context)
    visualization = LaunchConfiguration("visualization").perform(context)
    cmd = (
        f"cd {shlex.quote(ws)} && "
        f"export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:${{LD_LIBRARY_PATH:-}} && "
        f"NAV_MODE={shlex.quote(nav_mode)} "
        f"VISUALIZATION={shlex.quote(visualization)} "
        f"MAP_YAML={shlex.quote(map_yaml)} "
        f"PRIOR_PCD={shlex.quote(prior_pcd)} "
        f"bash tools/nav_tune/nav_round.sh "
        f"{shlex.quote(run)} {shlex.quote(gx)} {shlex.quote(gy)} "
        f"{shlex.quote(bx)} {shlex.quote(by)}"
    )
    return [ExecuteProcess(cmd=["bash", "-c", cmd], output="screen", emulate_tty=True)]


def generate_launch_description():
    home = os.path.expanduser("~")
    map_default = os.path.join(
        home, "2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup",
        "map/reality/lab_1124.yaml")
    pcd_default = os.path.join(
        home, "2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup",
        "pcd/reality/lab_1124.pcd")
    return LaunchDescription([
        DeclareLaunchArgument("run", default_value="loc_run"),
        DeclareLaunchArgument("nav_mode", default_value="4"),
        DeclareLaunchArgument("visualization", default_value="rviz"),
        DeclareLaunchArgument("map", default_value=map_default),
        DeclareLaunchArgument("prior_pcd_file", default_value=pcd_default),
        DeclareLaunchArgument("gx", default_value="2.10"),
        DeclareLaunchArgument("gy", default_value="-5.02"),
        DeclareLaunchArgument("bx", default_value="-0.15"),
        DeclareLaunchArgument("by", default_value="0.46"),
        OpaqueFunction(function=_run),
    ])
