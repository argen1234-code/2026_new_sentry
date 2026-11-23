#!/usr/bin/env python3
"""Replay recorded localization inputs in a private Linux network namespace."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time


WS = Path(__file__).resolve().parents[2]
CONFIG = WS / "src/sentry_localization/sentry_localization_bringup/config"
NAV_CONFIG = WS / "src/sentry_navigation/pb2025_nav_bringup/config/reality/nav2_params.yaml"
RECORDED_TF = "/loc_replay/recorded_tf"
JOINT_EDGE = ("base_link", "gimbal_big_yaw")
ODOM_EDGE = ("odom", "base_footprint")


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def replay(case, output):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from tf2_msgs.msg import TFMessage
    import yaml

    bag = Path(case["bag"]).expanduser().resolve()
    backend_only = case.get("backend_only", False)
    pcd = (WS.parent / case["pcd"]).resolve()
    if not pcd.is_file():
        raise FileNotFoundError(pcd)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    inputs = ["/registered_scan"] if backend_only else ["/livox/lidar", "/livox/imu"]
    inputs += ["/tf", "/tf_static"]
    if missing := set(inputs) - topic_types.keys():
        raise ValueError(f"Missing input topics: {sorted(missing)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf", "/tf_static"]))

    def joint_transforms(message):
        return [
            transform for transform in message.transforms
            if (transform.header.frame_id, transform.child_frame_id) == JOINT_EDGE
        ]

    static_frames = first_joint = None
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        message = deserialize_message(raw, TFMessage)
        if topic == "/tf_static":
            static_frames = message
            children = {transform.child_frame_id for transform in message.transforms}
            if children & {"map", "odom"}:
                raise ValueError("Recorded /tf_static contains localization output frames")
            parents = {transform.header.frame_id for transform in message.transforms}
            if "gimbal_big_yaw" not in parents - children:
                first_joint = []
        elif first_joint is None:
            first_joint = joint_transforms(message) or None
        if static_frames is not None and first_joint is not None:
            break
    del reader
    if static_frames is None or first_joint is None:
        raise ValueError("Missing recorded lidar extrinsics")

    output.mkdir(parents=True)
    (output / "case.json").write_text(json.dumps(case, indent=2) + "\n")
    debug_logs = output / "point_lio_debug"
    debug_logs.mkdir()
    executables = output / "bin"
    executables.mkdir()
    subprocess.run(["mount", "--bind", str(debug_logs),
                    str(WS / "src/sentry_localization/point_lio/Log")], check=True)
    rclpy.init(args=[])
    node = rclpy.create_node("loc_replay")
    try:
        static_pub = node.create_publisher(
            TFMessage, "/tf_static",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tf_pub = node.create_publisher(TFMessage, "/tf", 100)
        static_pub.publish(static_frames)

        def forward_kinematics(message):
            transforms = joint_transforms(message)
            if backend_only:
                transforms.extend(
                    transform for transform in message.transforms
                    if (transform.header.frame_id, transform.child_frame_id) == ODOM_EDGE)
            if transforms:
                tf_pub.publish(TFMessage(transforms=transforms))

        node.create_subscription(TFMessage, RECORDED_TF, forward_kinematics, 100)
        with ExitStack() as children:
            def start(label, args):
                log = children.enter_context((output / f"{label}.log").open("w"))
                proc = subprocess.Popen(args, cwd=output, stdout=log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
                children.callback(stop, proc)
                return proc

            def start_node(pkg, exe, name, params=(), extra=()):
                path = Path(get_package_prefix(pkg)) / "lib" / pkg / exe
                executable = executables / f"replay-{exe}"
                shutil.copy2(path, executable)
                args = [str(executable), "--ros-args", "-r", f"__node:={name}"]
                merged = {"use_sim_time": True}
                for config in params:
                    entries = yaml.safe_load(config.read_text())
                    merged.update(entries.get("/**", {}).get("ros__parameters", {}))
                    merged.update(entries.get(name, {}).get("ros__parameters", {}))
                merged["use_sim_time"] = True
                config = output / f"{name}.yaml"
                config.write_text(yaml.safe_dump({name: {"ros__parameters": merged}}))
                return start(name, args + ["--params-file", str(config), *extra])

            init = [float(value) for value in case.get("init_pose", [0] * 6)]
            estimator_params = ["-p", f"prior_pcd_file:={pcd}",
                                "-p", f"init_pose:={json.dumps(init)}"]
            if case.get("observability_shadow"):
                estimator_params.extend(["-p", "observability_shadow:=true"])
            estimator = start_node(
                "small_gicp_relocalization", "small_gicp_relocalization_node",
                "small_gicp_relocalization", [CONFIG / "small_gicp.yaml"],
                estimator_params)
            required = [estimator]
            if not backend_only:
                required.extend([
                    start_node("point_lio", "pointlio_mapping", "point_lio",
                               [CONFIG / "point_lio_mid360.yaml"],
                               ["-p", "pcd_save.pcd_save_en:=false"]),
                    start_node("loam_interface", "loam_interface_node", "loam_interface",
                               [NAV_CONFIG]),
                    start_node("sensor_scan_generation", "sensor_scan_generation_node",
                               "sensor_scan_generation", [NAV_CONFIG]),
                ])
            supervisor = start_node("sentry_safety", "localization_supervisor",
                                    "localization_supervisor", extra=[
                                        "-p", "cancel_service:=/loc_replay/cancel_goal"])
            recorder = start("record", ["ros2", "bag", "record", "-o", "bag",
                                        "/tf", "/tf_static", "/diagnostics", "/clock"])
            required.extend([supervisor, recorder])

            def check_processes():
                for proc in required:
                    if proc.poll() is not None:
                        raise RuntimeError(f"{proc.args[0]} exited ({proc.returncode})")

            # Before /clock starts, TF time zero queries the latest recorded joint.
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline:
                check_processes()
                if first_joint:
                    tf_pub.publish(TFMessage(transforms=first_joint))
                if any(info.node_name == "small_gicp_relocalization" for info in
                       node.get_subscriptions_info_by_topic("/registered_scan")):
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            else:
                raise RuntimeError("GICP input subscription did not become ready")

            player = start("play", ["ros2", "bag", "play", str(bag), "--clock", "100",
                                    "--delay", "2", "--disable-keyboard-controls",
                                    "--topics", *inputs[:-1], "--remap",
                                    f"/tf:={RECORDED_TF}"])
            began = time.monotonic()
            # 阶段65：可选的手动初值（/initialpose 消息），用于验证"手动锚点 + 启动保持"路径。
            # case["manual_init"] = [x, y, yaw]；播放 3 s 后发一次（连发 5 帧确保送达）。
            manual = case.get("manual_init")
            manual_pub = None
            manual_at = began + 8.0
            if manual:
                from geometry_msgs.msg import PoseWithCovarianceStamped
                manual_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
            while player.poll() is None:
                check_processes()
                if manual_pub is not None and time.monotonic() >= manual_at:
                    import math as _m
                    msg = PoseWithCovarianceStamped()
                    msg.header.frame_id = "map"
                    msg.header.stamp = node.get_clock().now().to_msg()
                    msg.pose.pose.position.x = float(manual[0])
                    msg.pose.pose.position.y = float(manual[1])
                    yaw = float(manual[2]) if len(manual) > 2 else 0.0
                    msg.pose.pose.orientation.z = _m.sin(yaw / 2.0)
                    msg.pose.pose.orientation.w = _m.cos(yaw / 2.0)
                    msg.pose.covariance[0] = 0.25
                    msg.pose.covariance[7] = 0.25
                    msg.pose.covariance[35] = 0.07
                    for _ in range(5):
                        manual_pub.publish(msg)
                        rclpy.spin_once(node, timeout_sec=0.02)
                        time.sleep(0.06)
                    manual_pub = None
                    print(f"[replay] 已发送手动初值 {manual}", flush=True)
                if time.monotonic() - began > 900:
                    raise TimeoutError("Replay exceeded 900 seconds")
                rclpy.spin_once(node, timeout_sec=0.1)
            if player.returncode:
                raise RuntimeError(f"Bag playback exited ({player.returncode})")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    subprocess.run([sys.executable, str(WS / "tools/nav_tune/loc_scorecard.py"),
                    str(output / "bag"), "--json", str(output / "score.json"),
                    "--input-bag", str(bag), "--reference-bag", str(bag)], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario")
    parser.add_argument("output", type=Path)
    parser.add_argument("--scenarios", type=Path, default=Path(__file__).with_name("scenarios.json"))
    parser.add_argument("--observability-shadow", action="store_true")
    parser.add_argument("--backend-only", action="store_true",
                        help="Reuse the recorded registered scan and odom-to-base TF")
    args = parser.parse_args()
    cases = json.loads(args.scenarios.read_text())
    if args.scenario not in cases:
        parser.error(f"Choose one of {', '.join(cases)}")
    namespace = ",".join(os.readlink(f"/proc/self/ns/{name}") for name in ("net", "mnt"))
    parent_namespace = os.environ.get("LOC_REPLAY_PARENT_NAMESPACES")
    if parent_namespace is None:
        command = ["unshare", "-Urnm", sys.executable, __file__, *sys.argv[1:]]
        os.environ["LOC_REPLAY_PARENT_NAMESPACES"] = namespace
        os.execvp(command[0], command)
    links = json.loads(subprocess.check_output(["ip", "-j", "link", "show"]))
    if (any(current == previous for current, previous in zip(
            namespace.split(","), parent_namespace.split(","))) or
            {link["ifname"] for link in links} != {"lo"}):
        raise RuntimeError("Replay requires a private, loopback-only network")
    subprocess.run(["ip", "link", "set", "lo", "up"], check=True)
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(30 + os.getpid() % 60))
    case = cases[args.scenario]
    case["observability_shadow"] = args.observability_shadow
    case["backend_only"] = args.backend_only
    replay(case, args.output.resolve())


if __name__ == "__main__":
    main()
