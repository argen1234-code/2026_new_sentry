"""Complete mapping workflow entry: reset MCU, start mapping stack, record bag,
and on Ctrl-C save 2D map + PCD, stop stack."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _run(context):
    ws = os.path.expanduser("~/2026_new_sentry/ros_ws")
    script = os.path.join(ws, "scripts", "start_mapping_full.sh")
    run = LaunchConfiguration("run").perform(context).strip()
    cmd = ["bash", script]
    if run:
        cmd.append(run)
    return [ExecuteProcess(cmd=cmd, output="screen", emulate_tty=True)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "run",
            default_value="",
            description="bag/map name; empty = map_<timestamp>",
        ),
        OpaqueFunction(function=_run),
    ])
