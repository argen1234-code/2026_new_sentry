#!/usr/bin/env python3
"""Convert the full 2026 sentry CAD export (Y-up) into the ROS description.

Input  : an extracted CAD export directory containing `robot.urdf` + `meshes/`
         (e.g. /tmp/model_new, unpacked from local_mvqnis5y_u11wyh_urdf_stl.zip).
Output : <pkg>/urdf/sentry_2026_full.urdf and <pkg>/meshes/sentry_2026_full/.

What it changes (nothing else is touched -- no geometry, no joint values):

1. Adds the root `base_footprint -> base_link` joint.  The CAD export is Y-up;
   one rigid rotation at the root turns the whole assembly into ROS Z-up:
       rpy = (pi/2, 0, pi/2)   (x_ros = z_cad, y_ros = x_cad, z_ros = y_cad)
   The 0.100 m lift places base_footprint on the floor (wheel contact plane,
   measured as the lowest point of the four wheel assemblies in the CAD).
2. Renames the wheel links/joints to the names usb_bridge publishes on
   serial/joint_states_raw (WHEEL_JOINTS in usb_bridge_node.py).
3. Renames the gimbal big-yaw link so it does not clash with the compat frame.
4. Adds the compatibility frames the navigation stack relies on
   (gimbal_yaw, imu_link, front_mid360).
5. Rewrites mesh paths to package:// and copies the 2136 STL files.

Run:  python3 ros_ws/tools/model/convert_sentry_full.py [SRC_DIR]
"""

import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np

PKG = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "..", "src", "sentry_description")
SRC_DEFAULT = "/tmp/model_new"

# CAD -> ROS rigid rotation: x_ros = z_cad, y_ros = x_cad, z_ros = y_cad.
ROOT_RPY = (math.pi / 2.0, 0.0, math.pi / 2.0)
# Floor offset: lowest point of the wheel assemblies is 0.100 m below the
# CAD base origin (computed from the four link_wheel* meshes).
ROOT_Z = 0.100

# CAD wheel link -> usb_bridge joint name.  +x is forward, +y is left.
WHEEL_RENAME = {
    "link_wheel1": "wheel_front_right",
    "link_wheel2": "wheel_back_right",
    "link_wheel3": "wheel_back_left",
    "link_wheel4": "wheel_front_left",
}
OTHER_RENAME = {
    "link_big_yaw": "gimbal_big_yaw",
}

# Lidar frame in the previous CAD export (same assembly, already in ROS
# coordinates with base_footprint on the floor):
#   front_mid360 = (0.060280, -0.114280, 0.203960), roll +0.383972 rad (22 deg)
OLD_LIDAR_XYZ = np.array([0.060280, -0.114280, 0.203960])
OLD_LIDAR_ROLL = 0.383972
# 实车标定（2026-11-20）：天花板平面与 IMU 重力一致，雷达真实 roll=23.46°（CAD 为 22.0°）。
# 生成后的 URDF 中 joint_ref_lidar rpy = (0.44123569, -1.55588798, -1.60252723)，
# 重新生成时需在 FK 后叠加对应的 1.69° 修正（base 系下，当前云台 yaw 时测得）。



def rpy_to_matrix(rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    r = math.atan2(R[2, 1], R[2, 2])
    y = math.atan2(R[1, 0], R[0, 0])
    return r, p, y


def transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(rpy)
    T[:3, 3] = xyz
    return T


def parse_vec(text):
    return [float(v) for v in text.split()]


def joint_tf(joint):
    origin = joint.find("origin")
    if origin is None:
        return np.eye(4)
    return transform(parse_vec(origin.get("xyz", "0 0 0")),
                     parse_vec(origin.get("rpy", "0 0 0")))


def world_transform(link, joints_by_child, cache):
    """Pose of `link` in the base_link (CAD) frame at zero joint angles."""
    if link in cache:
        return cache[link]
    if link not in joints_by_child:
        T = np.eye(4)  # base_link
    else:
        j = joints_by_child[link]
        T = world_transform(j.find("parent").get("link"),
                            joints_by_child, cache) @ joint_tf(j)
    cache[link] = T
    return T


def add_link(parent, name):
    el = ET.SubElement(parent, "link", {"name": name})
    return el


def add_fixed_joint(robot, name, parent, child, xyz, rpy):
    j = ET.SubElement(robot, "joint", {"name": name, "type": "fixed"})
    ET.SubElement(j, "parent", {"link": parent})
    ET.SubElement(j, "child", {"link": child})
    ET.SubElement(j, "origin", {
        "xyz": " ".join(f"{v:.8f}" for v in xyz),
        "rpy": " ".join(f"{v:.8f}" for v in rpy),
    })


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else SRC_DEFAULT
    urdf_in = os.path.join(src, "robot.urdf")
    if not os.path.isfile(urdf_in):
        sys.exit(f"no robot.urdf under {src}")

    tree = ET.parse(urdf_in)
    robot = tree.getroot()
    robot.set("name", "sentry_2026")

    # --- rename -----------------------------------------------------------
    rename = dict(WHEEL_RENAME)
    rename.update(OTHER_RENAME)
    for el in list(robot):
        tag = el.tag
        if tag == "link" and el.get("name") in rename:
            el.set("name", rename[el.get("name")])
        elif tag == "joint":
            name = el.get("name")
            for old, new in rename.items():
                if name == f"{old}_joint":
                    el.set("name", f"{new}_joint")
            for side in ("parent", "child"):
                node = el.find(side)
                if node is not None and node.get("link") in rename:
                    node.set("link", rename[node.get("link")])
    # Re-see renamed links through the joint tree.
    joints_by_child = {}
    for j in robot.findall("joint"):
        joints_by_child[j.find("child").get("link")] = j
    cache = {}

    # --- lidar frame relative to link_laser -------------------------------
    T_root = transform([0.0, 0.0, ROOT_Z], ROOT_RPY)
    T_laser_world = T_root @ world_transform("link_laser", joints_by_child, cache)
    T_lidar_world = transform(OLD_LIDAR_XYZ, [OLD_LIDAR_ROLL, 0.0, 0.0])
    T_laser_lidar = np.linalg.inv(T_laser_world) @ T_lidar_world
    lidar_xyz = T_laser_lidar[:3, 3]
    lidar_rpy = matrix_to_rpy(T_laser_lidar[:3, :3])

    # --- compatibility frames --------------------------------------------
    add_link(robot, "base_footprint")
    add_link(robot, "gimbal_yaw")
    add_link(robot, "imu_link")
    add_link(robot, "front_mid360")

    add_fixed_joint(robot, "base_footprint_to_base_link",
                    "base_footprint", "base_link",
                    [0.0, 0.0, ROOT_Z], list(ROOT_RPY))
    add_fixed_joint(robot, "gimbal_yaw_fixed_joint",
                    "base_link", "gimbal_yaw", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    add_fixed_joint(robot, "imu_link_joint",
                    "base_link", "imu_link", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    add_fixed_joint(robot, "joint_ref_lidar",
                    "link_laser", "front_mid360", lidar_xyz, lidar_rpy)

    # --- materials --------------------------------------------------------
    # The CAD export carries no colours; give each group a flat material so
    # RViz shows more than a red blob.
    materials = {
        "chassis_dark": "0.22 0.24 0.27 1.0",
        "gimbal_gray": "0.55 0.58 0.62 1.0",
        "wheel_black": "0.10 0.10 0.10 1.0",
        "accent_orange": "0.90 0.45 0.10 1.0",
    }
    for name, rgba in materials.items():
        m = ET.Element("material", {"name": name})
        ET.SubElement(m, "color", {"rgba": rgba})
        robot.insert(0, m)
    material_of = {}
    for link in robot.findall("link"):
        name = link.get("name")
        if name.startswith("wheel_"):
            material_of[name] = "wheel_black"
        elif name.startswith("link_trigger"):
            material_of[name] = "accent_orange"
        elif name in ("base_link", "gimbal_yaw", "imu_link", "base_footprint"):
            material_of[name] = "chassis_dark"
        elif name.startswith(("gimbal_", "link_")):
            material_of[name] = "gimbal_gray"
    for link in robot.findall("link"):
        mat = material_of.get(link.get("name"))
        if mat is None:
            continue
        for visual in link.findall("visual"):
            for old in visual.findall("material"):
                visual.remove(old)
            ET.SubElement(visual, "material", {"name": mat})

    # --- mesh paths -------------------------------------------------------
    mesh_out = os.path.join(PKG, "meshes", "sentry_2026_full")
    os.makedirs(mesh_out, exist_ok=True)
    copied = 0
    for mesh in robot.iter("mesh"):
        name = os.path.basename(mesh.get("filename"))
        src_file = os.path.join(src, "meshes", name)
        if not os.path.isfile(src_file):
            sys.exit(f"missing mesh {src_file}")
        dst = os.path.join(mesh_out, name)
        if not os.path.isfile(dst) or os.path.getmtime(dst) < os.path.getmtime(src_file):
            shutil.copy2(src_file, dst)
        copied += 1
        mesh.set("filename",
                 f"package://sentry_description/meshes/sentry_2026_full/{name}")

    # --- write ------------------------------------------------------------
    urdf_out = os.path.join(PKG, "urdf", "sentry_2026_full.urdf")
    os.makedirs(os.path.dirname(urdf_out), exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(urdf_out, encoding="utf-8", xml_declaration=True)

    print(f"links   : {len(robot.findall('link'))}")
    print(f"joints  : {len(robot.findall('joint'))}")
    print(f"meshes  : {copied} references -> {mesh_out}")
    print(f"urdf    : {urdf_out}")
    print(f"lidar in link_laser frame: xyz={np.round(lidar_xyz, 6).tolist()} "
          f"rpy={np.round(lidar_rpy, 6).tolist()}")


if __name__ == "__main__":
    main()
