"""单工程入口：通过语义参数选择建图/重定位和小陀螺开关。

用法：
  ros2 launch sentry_bringup full_localization.launch.py slam:=false spin:=true map:=lab_new_1224
  ros2 launch sentry_bringup full_localization.launch.py slam:=true run:=map_name

数值配置（地图、点云、锚点、目标点、yaw）全部在 config/map_profiles.yaml 中维护。
"""

import os
import shlex
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _truthy(value):
    return value.strip().lower() in ("1", "true", "yes", "on")


def _run(context):
    ws = os.path.expanduser("~/2026_new_sentry/ros_ws")
    slam = _truthy(LaunchConfiguration("slam").perform(context))
    spin = _truthy(LaunchConfiguration("spin").perform(context))
    map_name = LaunchConfiguration("map").perform(context).strip()
    run = LaunchConfiguration("run").perform(context).strip()
    tunnel = _truthy(LaunchConfiguration("tunnel").perform(context))

    if not run or run == "loc_run":
        run = time.strftime("map_%m%d_%H%M%S" if slam else "loc_%m%d_%H%M%S")

    if slam:
        script = os.path.join(ws, "scripts", "start_mapping_full.sh")
        return [ExecuteProcess(cmd=["bash", script, run], output="screen", emulate_tty=True)]

    profile_path = os.path.join(
        get_package_share_directory("sentry_bringup"), "config", "map_profiles.yaml")
    try:
        with open(profile_path, "r", encoding="utf-8") as f:
            profiles = (yaml.safe_load(f) or {}).get("maps", {})
    except Exception as exc:
        raise RuntimeError(f"读取地图配置失败 {profile_path}: {exc}")

    if map_name not in profiles:
        available = ", ".join(sorted(profiles.keys())) or "(空)"
        raise RuntimeError(f"未知地图配置 map:={map_name}；可用: {available}")

    p = profiles[map_name]
    nav_share = get_package_share_directory("pb2025_nav_bringup")
    map_yaml = p["map_yaml"]
    prior_pcd = p["prior_pcd"]
    if not os.path.isabs(map_yaml):
        map_yaml = os.path.join(nav_share, map_yaml)
    if not os.path.isabs(prior_pcd):
        prior_pcd = os.path.join(nav_share, prior_pcd)

    if tunnel:
        if slam:
            raise RuntimeError("tunnel:=true 不能和 slam:=true 同时使用")
        nav_share = get_package_share_directory("pb2025_nav_bringup")
        map_yaml = p["map_yaml"]
        prior_pcd = p["prior_pcd"]
        if not os.path.isabs(map_yaml):
            map_yaml = os.path.join(nav_share, map_yaml)
        if not os.path.isabs(prior_pcd):
            prior_pcd = os.path.join(nav_share, prior_pcd)
        cmd = (
            f"cd {shlex.quote(ws)} && "
            f"export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:${{LD_LIBRARY_PATH:-}} && "
            f"exec ros2 launch sentry_bringup sentry.launch.py "
            f"slam:=false chassis_transport:=usb enable_motion:=true "
            f"enable_referee:=false enable_decision:=false "
            f"auto_lift_roll:=false auto_nav_ready:=false host_mode:=6 "
            f"auto_tunnel_align:=true tunnel_align_map:={shlex.quote(map_name)} "
            f"use_wheel_fusion:=true visualization:=rviz "
            f"map:={shlex.quote(map_yaml)} prior_pcd_file:={shlex.quote(prior_pcd)}"
        )
        return [ExecuteProcess(cmd=["bash", "-c", cmd], output="screen", emulate_tty=True)]

    nav_mode = "3" if spin else "4"
    env = {
        "NAV_MODE": nav_mode,
        "VISUALIZATION": "rviz",
        "MAP_YAML": map_yaml,
        "PRIOR_PCD": prior_pcd,
        "REFX": str(p["ref_x"]),
        "REFY": str(p["ref_y"]),
        "REFYAW": str(p["ref_yaw"]),
        "YAW_OUT": str(p["yaw_out"]),
        "YAW_BACK": str(p["yaw_back"]),
        "USE_WHEEL_FUSION": "true",
        "AUTO_GOALS": "0",
        "AUTO_TUNNEL_ALIGN": "true",
        "TUNNEL_ALIGN_MAP": map_name,
    }
    env_prefix = " ".join(f"{k}={shlex.quote(v)}" for k, v in env.items())
    cmd = (
        f"cd {shlex.quote(ws)} && "
        f"export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:${{LD_LIBRARY_PATH:-}} && "
        f"{env_prefix} "
        f"bash tools/nav_tune/nav_round.sh "
        f"{shlex.quote(run)} {shlex.quote(str(p['gx']))} {shlex.quote(str(p['gy']))} "
        f"{shlex.quote(str(p['bx']))} {shlex.quote(str(p['by']))}"
    )
    return [ExecuteProcess(cmd=["bash", "-c", cmd], output="screen", emulate_tty=True)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "slam", default_value="false",
            description="false=重定位导航；true=建图流程"),
        DeclareLaunchArgument(
            "spin", default_value="false",
            description="重定位时是否启用小陀螺：true=HOLD(3)，false=CRUISE(4)"),
        DeclareLaunchArgument(
            "map", default_value="map_test_scene",
            description="地图配置名（config/map_profiles.yaml 中的 key）"),
        DeclareLaunchArgument(
            "run", default_value="",
            description="录包/地图名前缀；留空自动生成时间戳"),
        DeclareLaunchArgument(
            "tunnel", default_value="false",
            description="true=以过洞对准模式启动（host_mode=6，roll 收起、不自动抬 roll）"),
        OpaqueFunction(function=_run),
    ])
