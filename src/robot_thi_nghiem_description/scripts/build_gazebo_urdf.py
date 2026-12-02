#!/usr/bin/env python3
"""Build the Gazebo Noetic URDF + SDF from the CAD export robot_thi_nghiem.urdf.

The URDF is used by RViz / robot_state_publisher.
The SDF is used to spawn the robot in Gazebo, with ambient/diffuse colors matching the URDF
(Gazebo drops the URDF colors during the conversion).

--stage 1|2|3 (default 3):
  1 = CAD + casters (no diff drive, no sensors)
  2 = + diff drive / odom TF
  3 = + lidar C1 + camera D436  (== the full version; also writes the legacy name without _stage)
"""

import argparse
import math
import os
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

# Relocatable: resolve package root from this script (…/robot_thi_nghiem_description).
_SCRIPT_DIR = Path(__file__).resolve().parent
PKG = _SCRIPT_DIR.parent
_CAD_CANDIDATES = [
    PKG / "urdf" / "robot_thi_nghiem.urdf",
    PKG / "cad" / "robot_thi_nghiem.urdf",
    PKG.parent.parent / "cad" / "robot_thi_nghiem.urdf",
]
CAD = next((p for p in _CAD_CANDIDATES if p.is_file()), _CAD_CANDIDATES[0])
OUT_URDF = PKG / "urdf" / "robot_thi_nghiem_gazebo.urdf"
OUT_SDF = PKG / "urdf" / "robot_thi_nghiem_gazebo.sdf"
MESH_DIR = (PKG / "meshes").resolve()

WHEEL_RADIUS = 0.0325
WHEEL_WIDTH = 0.016
# Wheel centers measured from the mesh, not from the joint origin (the wheels are offset 2.6 mm along Y).
WHEEL_SEPARATION = 0.173
FOOTPRINT_Z = WHEEL_RADIUS

# Front/rear casters (mechanically accurate structure):
#   base_link + disk 058 (FIXED)
#     -swivel(Z, low friction)-> fork 094
#       -wheel(Y, low friction)-> wheel 044+059 (FIXED to each other; rubber tire with floor friction)
CASTER_RADIUS = 0.019
CASTER_WIDTH = 0.016
CASTER_WHEEL_X = 0.087
CASTER_WHEEL_Z = -0.0130
CASTER_SWIVEL_X = 0.068  # center of disk 058 (the disk is part of base_link)
CASTER_SWIVEL_Z = 0.0145
CASTER_WHEEL_OFFSET_X = CASTER_WHEEL_X - CASTER_SWIVEL_X  # +0.019
CASTER_WHEEL_OFFSET_Z = CASTER_WHEEL_Z - CASTER_SWIVEL_Z  # -0.0275
CASTER_OUT = PKG / "meshes" / "casters"
CASTER_WHEEL_SOURCES = ["base_link_044.stl", "base_link_059.stl"]  # tire + hub/rim
CASTER_FORK_SOURCES = ["base_link_094.stl"]  # fork
CASTER_DISK_KEEP_ON_BASE = ["base_link_058.stl"]  # swivel-bearing disk, FIXED on the body
CASTER_HIDE_FROM_BASE = set(CASTER_WHEEL_SOURCES + CASTER_FORK_SOURCES)

# Sensors — mounting positions: NO STEP file available yet (tam_nen_tang_*/tang_*_v3/
# tam_san_phu). Keep the values inferred from the CAD mesh bounding boxes; replace them once the STEP is available.
#   - Lidar (topmost): top of column base_link_103 z≈0.280–0.311 → z=0.305
#   - Camera D436 (level 4 / mounting leg): front-face cluster z≈0.225, x≈0.040
#     (base_link_086/031/130)
LIDAR_XYZ = (0.0, 0.0, 0.305)  # kept (no STEP yet); old = new
# RPLIDAR C1 (C1M1-R2): slamtec.com/en/c1/spec + datasheet C1 v1.0
LIDAR_MASS = 0.11  # kg (Slamtec)
LIDAR_BASE_XY = 0.0556  # m, body 55.6×55.6
LIDAR_HEIGHT = 0.0413  # m
LIDAR_SAMPLES = 500  # 5 kHz / 10 Hz → 0.72°
LIDAR_MIN_ANGLE = 0.0
LIDAR_MAX_ANGLE = 2.0 * math.pi
LIDAR_MIN_RANGE = 0.05  # m (70% white target)
LIDAR_MAX_RANGE = 12.0  # m; Gazebo does not simulate reflectivity → black objects are still detected out to 12 m
LIDAR_RANGE_RESOL = 0.015  # m
LIDAR_UPDATE_RATE = 10.0  # Hz typical
# ±30 mm = maximum error (datasheet). Use stddev = 15 mm ≈ half the max amplitude
# (≈ 2σ if the bound is taken as ~95%); this is not a distribution measured in sim.
LIDAR_NOISE_STDDEV = 0.015

CAMERA_XYZ = (0.040, 0.0, 0.225)  # kept (no STEP yet); old = new
# Intel RealSense D436 — realsenseai.com/products/d436 + retailer product page
CAMERA_SIZE = (0.025, 0.090, 0.025)  # depth×width×height; the long edge runs along the robot's Y axis
CAMERA_MASS = 0.075  # kg assumed (the manufacturer has not published the D436 mass)
# 8 Hz is enough for teaching; 30 Hz + TEB + the Gazebo GUI makes the control loop stall for seconds on a laptop.
CAMERA_UPDATE_RATE = 8.0
# Depth horizontal FOV 87°; RGB horizontal FOV 90° (D436). The sim uses the PAL plugin
# librealsense_gazebo_plugin (color + depth + ired1/2), not openni.
# 640×480 + 8 Hz: a laptop renders smoothly when recording demos (the real camera goes up to 1280×720 / 90).
CAMERA_HFOV = 1.5184  # 87° depth
CAMERA_COLOR_HFOV = 1.5708  # 90° RGB
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_NEAR = 0.28  # Min-Z ~0.28 m (retailer); the datasheet also lists ~0.2 m
CAMERA_FAR = 3.0  # ideal range up to 3 m; no official maximum
# Gazebo sensor prefix = "camera" → sensor names cameracolor/cameradepth/...
CAMERA_RS_PREFIX = "camera"

# Mass of the original CAD body (before splitting off the casters); the CoM is updated when sensors are attached.
BASE_MASS = 2.5
BASE_COM = (0.0, 0.0, 0.12)
BASE_IXX, BASE_IYY, BASE_IZZ = 0.0324, 0.0333, 0.0175


def indent(elem, level=0):
    pad = "\n" + level * "  "
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = pad + "  "
        for child in elem:
            indent(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = pad
    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = pad


def inertial(mass, ixx, iyy, izz, xyz="0 0 0"):
    el = ET.Element("inertial")
    origin = ET.SubElement(el, "origin", xyz=xyz, rpy="0 0 0")
    ET.SubElement(el, "mass", value=f"{mass:.8g}")
    ET.SubElement(
        el,
        "inertia",
        ixx=f"{ixx:.8g}",
        ixy="0",
        ixz="0",
        iyy=f"{iyy:.8g}",
        iyz="0",
        izz=f"{izz:.8g}",
    )
    del origin
    return el


def add_box(link, xyz, size):
    # Do not set a name: Gazebo 11 drops friction if the collision has a name attribute.
    col = ET.SubElement(link, "collision")
    ET.SubElement(col, "origin", xyz=xyz, rpy="0 0 0")
    box = ET.SubElement(ET.SubElement(col, "geometry"), "box")
    box.set("size", size)


def add_wheel_cylinder(link):
    col = ET.SubElement(link, "collision")
    ET.SubElement(col, "origin", xyz="0 0 0", rpy="1.57079632679 0 0")
    cyl = ET.SubElement(ET.SubElement(col, "geometry"), "cylinder")
    cyl.set("radius", f"{WHEEL_RADIUS:.4f}")
    cyl.set("length", f"{WHEEL_WIDTH:.4f}")


def _read_binary_stl(path):
    data = path.read_bytes()
    ntri = struct.unpack_from("<I", data, 80)[0]
    tris = []
    for i in range(ntri):
        off = 84 + i * 50
        nrm = struct.unpack_from("<fff", data, off)
        v1 = struct.unpack_from("<fff", data, off + 12)
        v2 = struct.unpack_from("<fff", data, off + 24)
        v3 = struct.unpack_from("<fff", data, off + 36)
        attr = struct.unpack_from("<H", data, off + 48)[0]
        tris.append((nrm, v1, v2, v3, attr))
    return data[:80], tris


def _write_binary_stl(path, header80, tris):
    path.parent.mkdir(parents=True, exist_ok=True)
    out = bytearray(header80[:80].ljust(80, b"\0"))
    out += struct.pack("<I", len(tris))
    for nrm, v1, v2, v3, attr in tris:
        out += struct.pack("<fff", *nrm)
        out += struct.pack("<fff", *v1)
        out += struct.pack("<fff", *v2)
        out += struct.pack("<fff", *v3)
        out += struct.pack("<H", attr)
    path.write_bytes(out)


def _xform_point(x, y, z, origin, yaw):
    """Transform a point (mm) from the base frame to the link frame (origin in meters, yaw in rad)."""
    # STL is in mm; the origin/caster constants are in meters.
    px, py, pz = x * 0.001 - origin[0], y * 0.001 - origin[1], z * 0.001 - origin[2]
    c, s = math.cos(-yaw), math.sin(-yaw)
    rx = c * px - s * py
    ry = s * px + c * py
    return rx * 1000.0, ry * 1000.0, pz * 1000.0


def _xform_normal(nx, ny, nz, yaw):
    c, s = math.cos(-yaw), math.sin(-yaw)
    return c * nx - s * ny, s * nx + c * ny, nz


def split_caster_mesh(src_name, side, origin_m, yaw, x_min_mm, x_max_mm, out_name):
    """Split off one side of a CAD mesh and move it to the caster link origin (mm, keeping the STL scale)."""
    header, tris = _read_binary_stl(MESH_DIR / src_name)
    kept = []
    for nrm, v1, v2, v3, attr in tris:
        cx = (v1[0] + v2[0] + v3[0]) / 3.0
        if not (x_min_mm <= cx <= x_max_mm):
            continue
        if side == "front" and cx <= 0:
            continue
        if side == "rear" and cx >= 0:
            continue
        n2 = _xform_normal(*nrm, yaw)
        p1 = _xform_point(*v1, origin_m, yaw)
        p2 = _xform_point(*v2, origin_m, yaw)
        p3 = _xform_point(*v3, origin_m, yaw)
        kept.append((n2, p1, p2, p3, attr))
    out = CASTER_OUT / out_name
    _write_binary_stl(out, header, kept)
    return out, len(kept)


def prepare_caster_meshes():
    """Generate the front/rear caster meshes in their respective link frames.

    Disk 058 is not split off: it stays on base_link (body + disk = one piece).
    """
    CASTER_OUT.mkdir(parents=True, exist_ok=True)
    # Delete the old caster meshes (including versions that wrongly split off disk 058).
    for old in CASTER_OUT.glob("*.stl"):
        old.unlink()

    specs = []
    for side, sign, yaw in (
        ("front", 1.0, 0.0),
        ("rear", -1.0, math.pi),
    ):
        wheel_origin = (sign * CASTER_WHEEL_X, 0.0, CASTER_WHEEL_Z)
        # The fork joint origin coincides with the center of disk 058 on base_link.
        swivel_origin = (sign * CASTER_SWIVEL_X, 0.0, CASTER_SWIVEL_Z)
        tip_min, tip_max = (50.0, 120.0) if sign > 0 else (-120.0, -50.0)

        for src in CASTER_WHEEL_SOURCES:
            out_name = f"{side}_wheel_from_{Path(src).stem}.stl"
            path, n = split_caster_mesh(src, side, wheel_origin, yaw, tip_min, tip_max, out_name)
            specs.append(("wheel", side, src, path.name, n))

        for src in CASTER_FORK_SOURCES:
            out_name = f"{side}_fork_from_{Path(src).stem}.stl"
            path, n = split_caster_mesh(src, side, swivel_origin, yaw, tip_min, tip_max, out_name)
            specs.append(("fork", side, src, path.name, n))
    return specs


def add_mesh_visual(link, filename, rgba, scale="0.001 0.001 0.001"):
    vis = ET.SubElement(link, "visual")
    mesh = ET.SubElement(ET.SubElement(vis, "geometry"), "mesh")
    mesh.set("filename", f"package://robot_thi_nghiem_description/meshes/casters/{filename}")
    mesh.set("scale", scale)
    mat = ET.SubElement(vis, "material", name=Path(filename).stem)
    ET.SubElement(mat, "color", rgba=rgba)


def add_caster_collision(link):
    col = ET.SubElement(link, "collision")
    ET.SubElement(col, "origin", xyz="0 0 0", rpy="1.57079632679 0 0")
    cyl = ET.SubElement(ET.SubElement(col, "geometry"), "cylinder")
    cyl.set("radius", f"{CASTER_RADIUS:.4f}")
    cyl.set("length", f"{CASTER_WIDTH:.4f}")


def hide_caster_meshes_from_base(base_link, colors):
    """Remove the CAD caster visuals from the base so they are not duplicated when the fork swivels."""
    removed = []
    for vis in list(base_link.findall("visual")):
        mesh = vis.find("geometry/mesh")
        if mesh is None:
            continue
        name = Path(mesh.get("filename")).name
        if name in CASTER_HIDE_FROM_BASE:
            col = vis.find("material/color")
            if col is not None and col.get("rgba"):
                colors[name] = col.get("rgba").strip()
            base_link.remove(vis)
            removed.append(name)
    return removed


def add_caster_assembly(robot, prefix, sign, colors):
    """Caster that matches the CAD mechanics.

    base_link (+ disk 058 FIXED)
      --swivel(Z)--> fork 094
        --wheel(Y)--> wheel 044+059 (rubber tire + hub/rim FIXED)
    """
    side = "front" if sign > 0 else "rear"
    yaw = 0.0 if sign > 0 else math.pi
    swivel_x = sign * CASTER_SWIVEL_X

    fork_link_name = f"{prefix}_fork_link"
    wheel_link_name = f"{prefix}_wheel_link"

    fork = ET.SubElement(robot, "link", name=fork_link_name)
    fork.append(inertial(0.03, 2e-5, 2e-5, 2e-5))
    for src in CASTER_FORK_SOURCES:
        fname = f"{side}_fork_from_{Path(src).stem}.stl"
        rgba = colors.get(src, "0.55 0.55 0.58 1")
        add_mesh_visual(fork, fname, rgba)

    # The fork rotates about the vertical axis of disk 058 (the disk is part of the base).
    swivel_joint = ET.SubElement(robot, "joint", name=f"{prefix}_swivel_joint", type="continuous")
    ET.SubElement(swivel_joint, "parent", link="base_link")
    ET.SubElement(swivel_joint, "child", link=fork_link_name)
    ET.SubElement(
        swivel_joint,
        "origin",
        xyz=f"{swivel_x:.4f} 0 {CASTER_SWIVEL_Z:.4f}",
        rpy=f"0 0 {yaw:.8f}",
    )
    ET.SubElement(swivel_joint, "axis", xyz="0 0 1")
    ET.SubElement(swivel_joint, "dynamics", damping="0.001", friction="0.0")

    # E4: mass 0.15 kg; Ixx=Izz=m(3r²+w²)/12, Iyy=½ m r² (cylinder about the wheel axis).
    mass = 0.15
    r, w = CASTER_RADIUS, CASTER_WIDTH
    ixx = (1.0 / 12.0) * mass * (3 * r * r + w * w)
    iyy = 0.5 * mass * r * r

    wheel = ET.SubElement(robot, "link", name=wheel_link_name)
    wheel.append(inertial(mass, ixx, iyy, ixx))
    add_caster_collision(wheel)
    for src in CASTER_WHEEL_SOURCES:
        fname = f"{side}_wheel_from_{Path(src).stem}.stl"
        rgba = colors.get(src, "0.12 0.12 0.14 1")
        add_mesh_visual(wheel, fname, rgba)

    # The hub rotates about the fork's wheel axis; the tire is FIXED to the hub (same link).
    wheel_joint = ET.SubElement(robot, "joint", name=f"{prefix}_wheel_joint", type="continuous")
    ET.SubElement(wheel_joint, "parent", link=fork_link_name)
    ET.SubElement(wheel_joint, "child", link=wheel_link_name)
    ET.SubElement(
        wheel_joint,
        "origin",
        xyz=f"{CASTER_WHEEL_OFFSET_X:.4f} 0 {CASTER_WHEEL_OFFSET_Z:.4f}",
        rpy="0 0 0",
    )
    ET.SubElement(wheel_joint, "axis", xyz="0 1 0")
    ET.SubElement(wheel_joint, "dynamics", damping="0.001", friction="0.0")

    return wheel_link_name


def absorb_fixed_children(robot, parent_name):
    """Merge the meshes of every fixed joint into the parent link.

    Gazebo merges fixed joints and then drops friction on collisions that were renamed.
    Once no fixed joints remain, the contact parameters are preserved.
    """
    parent = next(link for link in robot.findall("link") if link.get("name") == parent_name)
    pending = True
    while pending:
        pending = False
        for joint in list(robot.findall("joint")):
            if joint.get("type") != "fixed":
                continue
            if joint.find("parent").get("link") != parent_name:
                continue
            child_name = joint.find("child").get("link")
            child = next(link for link in robot.findall("link") if link.get("name") == child_name)
            for visual in list(child.findall("visual")):
                parent.append(visual)
            robot.remove(joint)
            robot.remove(child)
            pending = True


def gazebo_mu(robot, link, mu1, mu2, kp, kd, fdir1=None, max_vel=None, min_depth="0.001"):
    gazebo = ET.SubElement(robot, "gazebo", reference=link)
    for tag, value in (
        ("mu1", mu1),
        ("mu2", mu2),
        ("kp", kp),
        ("kd", kd),
        ("minDepth", min_depth),
    ):
        el = ET.SubElement(gazebo, tag)
        el.text = value
    if max_vel is not None:
        el = ET.SubElement(gazebo, "maxVel")
        el.text = max_vel
    # fdir1="" disables the direction; fdir1=None + *wheel_link → default "1 0 0".
    if fdir1:
        fdir = ET.SubElement(gazebo, "fdir1")
        fdir.text = fdir1
    elif fdir1 is None and link.endswith("wheel_link"):
        fdir = ET.SubElement(gazebo, "fdir1")
        fdir.text = "1 0 0"


def mesh_colors(robot):
    """map mesh basename -> rgba (string as in the URDF)."""
    colors = {}
    for visual in robot.iter("visual"):
        mesh = visual.find("geometry/mesh")
        color = visual.find("material/color")
        if mesh is None or color is None:
            continue
        rgba = (color.get("rgba") or "").strip()
        if not rgba:
            continue
        name = Path(mesh.get("filename")).name
        colors[name] = rgba
        # For the split caster meshes: also map the original source name if it appears in the file name.
        for src in CASTER_HIDE_FROM_BASE:
            stem = Path(src).stem
            if stem in name:
                colors[src] = rgba
    return colors


def cylinder_inertia(mass, radius, height):
    """Ixx=Iyy=m(3r²+h²)/12, Izz=½ m r² (Z axis)."""
    ixx = (1.0 / 12.0) * mass * (3.0 * radius * radius + height * height)
    izz = 0.5 * mass * radius * radius
    return ixx, ixx, izz


def box_inertia(mass, sx, sy, sz):
    ixx = (1.0 / 12.0) * mass * (sy * sy + sz * sz)
    iyy = (1.0 / 12.0) * mass * (sx * sx + sz * sz)
    izz = (1.0 / 12.0) * mass * (sx * sx + sy * sy)
    return ixx, iyy, izz


def combined_com(parts):
    """parts: list of (mass, x, y, z). Returns (M, cx, cy, cz)."""
    m_tot = sum(p[0] for p in parts)
    if m_tot <= 0:
        return 0.0, 0.0, 0.0, 0.0
    cx = sum(p[0] * p[1] for p in parts) / m_tot
    cy = sum(p[0] * p[2] for p in parts) / m_tot
    cz = sum(p[0] * p[3] for p in parts) / m_tot
    return m_tot, cx, cy, cz


def add_lidar(robot):
    """Frame + CPU ray sensor → /scan. The shape comes from the CAD mesh on base_link — no duplicate visual is added.

    Source of the ray parameters: slamtec.com/en/c1/spec, datasheet C1 v1.0.
    """
    # Inertia approximated by the 55.6×55.6×41.3 mm bounding box (the mass is still on lidar_link).
    ixx, iyy, izz = box_inertia(LIDAR_MASS, LIDAR_BASE_XY, LIDAR_BASE_XY, LIDAR_HEIGHT)
    link = ET.SubElement(robot, "link", name="lidar_link")
    link.append(inertial(LIDAR_MASS, ixx, iyy, izz))
    # No box/cylinder is attached: the CAD URDF already has the lidar mesh inside base_link_*.

    joint = ET.SubElement(robot, "joint", name="lidar_joint", type="fixed")
    ET.SubElement(joint, "parent", link="base_link")
    ET.SubElement(joint, "child", link="lidar_link")
    ET.SubElement(
        joint,
        "origin",
        xyz=f"{LIDAR_XYZ[0]:.4f} {LIDAR_XYZ[1]:.4f} {LIDAR_XYZ[2]:.4f}",
        rpy="0 0 0",
    )

    gazebo = ET.SubElement(robot, "gazebo", reference="lidar_link")
    sensor = ET.SubElement(gazebo, "sensor", type="ray", name="lidar_sensor")
    ET.SubElement(sensor, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(sensor, "visualize").text = "true"
    ET.SubElement(sensor, "update_rate").text = f"{LIDAR_UPDATE_RATE:.1f}"
    ray = ET.SubElement(sensor, "ray")
    scan = ET.SubElement(ray, "scan")
    horiz = ET.SubElement(scan, "horizontal")
    ET.SubElement(horiz, "samples").text = str(LIDAR_SAMPLES)
    ET.SubElement(horiz, "resolution").text = "1"
    ET.SubElement(horiz, "min_angle").text = f"{LIDAR_MIN_ANGLE:.8f}"
    ET.SubElement(horiz, "max_angle").text = f"{LIDAR_MAX_ANGLE:.8f}"
    # A single horizontal plane; the 0–1.5° pitch of the real C1 is ignored.
    rng = ET.SubElement(ray, "range")
    ET.SubElement(rng, "min").text = f"{LIDAR_MIN_RANGE}"
    ET.SubElement(rng, "max").text = f"{LIDAR_MAX_RANGE}"
    ET.SubElement(rng, "resolution").text = f"{LIDAR_RANGE_RESOL}"
    noise = ET.SubElement(ray, "noise")
    ET.SubElement(noise, "type").text = "gaussian"
    ET.SubElement(noise, "mean").text = "0.0"
    ET.SubElement(noise, "stddev").text = f"{LIDAR_NOISE_STDDEV}"
    plugin = ET.SubElement(
        sensor,
        "plugin",
        name="gazebo_ros_lidar",
        filename="libgazebo_ros_laser.so",
    )
    ET.SubElement(plugin, "topicName").text = "/scan"
    ET.SubElement(plugin, "frameName").text = "lidar_link"
    return LIDAR_XYZ


def _add_optical_child(robot, parent_link, frame_name, optical_name, y_offset=0.0):
    """Frame link + optical link (ROS optical rpy) attached to the parent."""
    frame = ET.SubElement(robot, "link", name=frame_name)
    frame.append(inertial(1e-4, 1e-8, 1e-8, 1e-8))
    j = ET.SubElement(robot, "joint", name=f"{frame_name}_joint", type="fixed")
    ET.SubElement(j, "parent", link=parent_link)
    ET.SubElement(j, "child", link=frame_name)
    ET.SubElement(j, "origin", xyz=f"0 {y_offset:.4f} 0", rpy="0 0 0")

    opt = ET.SubElement(robot, "link", name=optical_name)
    opt.append(inertial(1e-4, 1e-8, 1e-8, 1e-8))
    oj = ET.SubElement(robot, "joint", name=f"{optical_name}_joint", type="fixed")
    ET.SubElement(oj, "parent", link=frame_name)
    ET.SubElement(oj, "child", link=optical_name)
    ET.SubElement(
        oj,
        "origin",
        xyz="0 0 0",
        rpy=f"{-math.pi / 2:.8f} 0 {-math.pi / 2:.8f}",
    )


def _gazebo_rs_camera_sensor(parent, name, sensor_type, hfov, img_format=None):
    """A single color/IR/depth sensor for the PAL RealSense plugin."""
    sensor = ET.SubElement(parent, "sensor", type=sensor_type, name=name)
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = f"{CAMERA_UPDATE_RATE:.1f}"
    ET.SubElement(sensor, "visualize").text = "false"
    cam_el = ET.SubElement(sensor, "camera")
    ET.SubElement(cam_el, "horizontal_fov").text = f"{hfov}"
    img = ET.SubElement(cam_el, "image")
    ET.SubElement(img, "width").text = str(CAMERA_WIDTH)
    ET.SubElement(img, "height").text = str(CAMERA_HEIGHT)
    if img_format:
        ET.SubElement(img, "format").text = img_format
    clip = ET.SubElement(cam_el, "clip")
    ET.SubElement(clip, "near").text = f"{CAMERA_NEAR}"
    ET.SubElement(clip, "far").text = f"{CAMERA_FAR}"
    return sensor


def add_camera(robot, mode="sim"):
    """Mount camera_link on the base.

    mode=sim  — optical frames + the PAL Gazebo plugin librealsense_gazebo_plugin
                (color/depth/infra, RealSense-style topics).
    mode=real — camera_link only; optical frames/TF/topics come from realsense2_camera (USB).
    The camera's CAD shape is already on the base — no duplicate visual.
    """
    if mode not in ("sim", "real"):
        raise SystemExit(f"camera mode must be sim|real, got {mode}")

    sx, sy, sz = CAMERA_SIZE
    ixx, iyy, izz = box_inertia(CAMERA_MASS, sx, sy, sz)
    cam = ET.SubElement(robot, "link", name="camera_link")
    cam.append(inertial(CAMERA_MASS, ixx, iyy, izz))

    joint = ET.SubElement(robot, "joint", name="camera_joint", type="fixed")
    ET.SubElement(joint, "parent", link="base_link")
    ET.SubElement(joint, "child", link="camera_link")
    ET.SubElement(
        joint,
        "origin",
        xyz=f"{CAMERA_XYZ[0]:.4f} {CAMERA_XYZ[1]:.4f} {CAMERA_XYZ[2]:.4f}",
        rpy="0 0 0",
    )

    if mode == "real":
        robot.insert(
            0,
            ET.Comment(
                " Camera D436: camera_link = mount point; USB driver = "
                "realsense2_camera (tf_prefix=camera). No Gazebo plugin."
            ),
        )
        return CAMERA_XYZ

    # Nominal frames (D430 baseline 50 mm): infra2 is offset −0.05 m along Y; color +0.015.
    _add_optical_child(robot, "camera_link", "camera_depth_frame", "camera_depth_optical_frame")
    _add_optical_child(
        robot, "camera_link", "camera_infra1_frame", "camera_infra1_optical_frame", 0.0
    )
    _add_optical_child(
        robot, "camera_link", "camera_infra2_frame", "camera_infra2_optical_frame", -0.05
    )
    _add_optical_child(
        robot, "camera_link", "camera_color_frame", "camera_color_optical_frame", 0.015
    )
    # Legacy alias for RViz/lab: camera_optical_link = depth optical.
    opt = ET.SubElement(robot, "link", name="camera_optical_link")
    opt.append(inertial(1e-4, 1e-8, 1e-8, 1e-8))
    opt_joint = ET.SubElement(robot, "joint", name="camera_optical_joint", type="fixed")
    ET.SubElement(opt_joint, "parent", link="camera_depth_optical_frame")
    ET.SubElement(opt_joint, "child", link="camera_optical_link")
    ET.SubElement(opt_joint, "origin", xyz="0 0 0", rpy="0 0 0")

    # Sensor names = prefix + {color,ired1,ired2,depth} (PAL RealSensePlugin).
    pfx = CAMERA_RS_PREFIX
    gazebo = ET.SubElement(robot, "gazebo", reference="camera_link")
    _gazebo_rs_camera_sensor(
        gazebo, f"{pfx}color", "camera", CAMERA_COLOR_HFOV, "RGB_INT8"
    )
    _gazebo_rs_camera_sensor(
        gazebo, f"{pfx}ired1", "camera", CAMERA_HFOV, "L_INT8"
    )
    _gazebo_rs_camera_sensor(
        gazebo, f"{pfx}ired2", "camera", CAMERA_HFOV, "L_INT8"
    )
    _gazebo_rs_camera_sensor(gazebo, f"{pfx}depth", "depth", CAMERA_HFOV)

    # Model plugin: NodeHandle = plugin name → /camera/...
    plugin_host = ET.SubElement(robot, "gazebo")
    plugin = ET.SubElement(
        plugin_host,
        "plugin",
        name="camera",
        filename="librealsense_gazebo_plugin.so",
    )
    rate = f"{CAMERA_UPDATE_RATE:.1f}"
    fields = {
        "prefix": pfx,
        "depthUpdateRate": rate,
        "colorUpdateRate": rate,
        "infraredUpdateRate": rate,
        "depthTopicName": "depth/image_raw",
        "depthCameraInfoTopicName": "depth/camera_info",
        "colorTopicName": "color/image_raw",
        "colorCameraInfoTopicName": "color/camera_info",
        "infrared1TopicName": "infra1/image_raw",
        "infrared1CameraInfoTopicName": "infra1/camera_info",
        "infrared2TopicName": "infra2/image_raw",
        "infrared2CameraInfoTopicName": "infra2/camera_info",
        "colorOpticalframeName": "camera_color_optical_frame",
        "depthOpticalframeName": "camera_depth_optical_frame",
        "infrared1OpticalframeName": "camera_infra1_optical_frame",
        "infrared2OpticalframeName": "camera_infra2_optical_frame",
        "rangeMinDepth": f"{CAMERA_NEAR}",
        "rangeMaxDepth": f"{CAMERA_FAR}",
        "pointCloud": "true",
        "pointCloudTopicName": "depth/points",
        "pointCloudCutoff": f"{CAMERA_NEAR}",
        "pointCloudCutoffMax": f"{CAMERA_FAR}",
    }
    for key, value in fields.items():
        ET.SubElement(plugin, key).text = value
    return CAMERA_XYZ


def write_colored_sdf(urdf_path, colors, sdf_path):
    """Run gz sdf -p, then attach ambient/diffuse according to the URDF colors."""
    env = os.environ.copy()
    # Some installations require sourcing setup; call it directly if it is on PATH.
    result = subprocess.run(
        ["gz", "sdf", "-p", str(urdf_path)],
        check=True,
        capture_output=True,
        text=True,
        env=env,
    )
    sdf_root = ET.fromstring(result.stdout)
    if sdf_root.tag != "sdf":
        wrap = ET.Element("sdf", version="1.6")
        wrap.append(sdf_root)
        sdf_root = wrap

    def paint(visual, rgba):
        for old in list(visual.findall("material")):
            visual.remove(old)
        mat = ET.SubElement(visual, "material")
        ET.SubElement(mat, "ambient").text = rgba
        ET.SubElement(mat, "diffuse").text = rgba
        ET.SubElement(mat, "specular").text = "0.1 0.1 0.1 1"
        ET.SubElement(mat, "emissive").text = "0 0 0 1"

    colored = 0
    missing = []
    for visual in sdf_root.iter("visual"):
        uri_el = visual.find("geometry/mesh/uri")
        if uri_el is not None and (uri_el.text or "").strip():
            basename = Path(uri_el.text.strip()).name
            rgba = colors.get(basename)
            if rgba is None:
                missing.append(basename)
                rgba = "0.7 0.7 0.7 1"
            # Regular mesh or an already-split caster mesh.
            if "casters/" in (uri_el.text or "") or basename.startswith(("front_", "rear_")):
                uri_el.text = f"file://{CASTER_OUT / basename}"
            else:
                uri_el.text = f"file://{MESH_DIR / basename}"
            paint(visual, rgba)
            colored += 1
            continue

    indent(sdf_root)
    sdf_path.write_text(
        "<?xml version='1.0'?>\n" + ET.tostring(sdf_root, encoding="unicode") + "\n",
        encoding="utf-8",
    )
    print(f"wrote {sdf_path} ({sdf_path.stat().st_size} bytes), colored visuals={colored}")
    if missing:
        print(f"warning: {len(missing)} meshes have no URDF color, using gray")


def build_stage(
    stage: int,
    publish_odom_tf: bool = True,
    name_suffix: str = "",
    camera_mode: str = "sim",
):
    if stage not in (1, 2, 3):
        raise SystemExit(f"--stage must be 1|2|3, got {stage}")
    if camera_mode not in ("sim", "real"):
        raise SystemExit(f"camera_mode must be sim|real, got {camera_mode}")
    if camera_mode == "real" and stage < 3:
        raise SystemExit("camera_mode=real can only be used with stage 3")

    robot_in = ET.parse(CAD).getroot()
    for link in robot_in.findall("link"):
        name = link.get("name")
        if name == "base_link":
            link.append(
                inertial(
                    BASE_MASS,
                    BASE_IXX,
                    BASE_IYY,
                    BASE_IZZ,
                    f"{BASE_COM[0]:.4f} {BASE_COM[1]:.4f} {BASE_COM[2]:.4f}",
                )
            )
        elif name in ("left_wheel_link", "right_wheel_link"):
            link.append(inertial(0.12, 3.43e-5, 6.34e-5, 3.43e-5))
            add_wheel_cylinder(link)
    absorb_fixed_children(robot_in, "left_wheel_link")
    absorb_fixed_children(robot_in, "right_wheel_link")
    absorb_fixed_children(robot_in, "base_link")

    base = next(link for link in robot_in.findall("link") if link.get("name") == "base_link")
    # The body box sits above the ground; the bottom of the drive wheels/casters is at z = -0.0325.
    add_box(base, "0 0 0.15", "0.16 0.14 0.26")

    # CAD colors, before the caster meshes are removed from the base.
    colors = mesh_colors(robot_in)
    removed = hide_caster_meshes_from_base(base, colors)
    # Disk 058 must remain on base_link — the body and disk are one piece.
    base_meshes = {
        Path(m.get("filename")).name
        for m in base.iter("mesh")
        if m.get("filename")
    }
    for disk in CASTER_DISK_KEEP_ON_BASE:
        if disk not in base_meshes:
            raise SystemExit(f"disk {disk} must be on base_link (body+disk are one piece)")

    specs = prepare_caster_meshes()
    print(f"caster meshes prepared: {len(specs)} parts; removed from base: {sorted(set(removed))}")
    print(f"disk kept on base_link: {CASTER_DISK_KEEP_ON_BASE}")

    front_wheel = add_caster_assembly(robot_in, "front_caster", 1.0, colors)
    rear_wheel = add_caster_assembly(robot_in, "rear_caster", -1.0, colors)

    robot_in.insert(0, ET.Comment(
        " Caster: base_link already includes disk 058 (one piece); fork 094 rotates about Z; wheel 044+059 rotates about Y. "
    ))

    fixed = [j.get("name") for j in robot_in.findall("joint") if j.get("type") == "fixed"]
    if fixed:
        raise SystemExit(f"fixed joints remain (before attaching sensors): {fixed}")

    # Sensors (stage ≥ 3): fixed joints — added after absorbing the CAD; not merged into the base.
    if stage >= 3:
        add_lidar(robot_in)
        add_camera(robot_in, mode=camera_mode)

    com_parts = [
        (BASE_MASS, *BASE_COM),
        (0.12, 0.0, 0.0839, 0.0),
        (0.12, 0.0, -0.0839, 0.0),
        (0.03, CASTER_SWIVEL_X, 0.0, CASTER_SWIVEL_Z),
        (0.03, -CASTER_SWIVEL_X, 0.0, CASTER_SWIVEL_Z),
        (0.15, CASTER_WHEEL_X, 0.0, CASTER_WHEEL_Z),
        (0.15, -CASTER_WHEEL_X, 0.0, CASTER_WHEEL_Z),
    ]
    if stage >= 3:
        com_parts.extend(
            [
                (LIDAR_MASS, *LIDAR_XYZ),
                (CAMERA_MASS, *CAMERA_XYZ),
            ]
        )
        if camera_mode == "sim":
            # depth/infra1/infra2/color frames + opticals + alias camera_optical_link
            for _ in range(9):
                com_parts.append((1e-4, *CAMERA_XYZ))
        print(
            f"sensors: lidar@{LIDAR_XYZ} camera@{CAMERA_XYZ} "
            f"mode={camera_mode} plugin=realsense_gazebo "
            f"(inferred from the CAD bbox, must be checked against STEP)"
        )
    else:
        print(f"stage {stage}: no lidar/camera attached")

    m_tot, cx, cy, cz = combined_com(com_parts)
    print(
        f"CoM (stage {stage}): M={m_tot:.4f} kg, xyz=({cx:.4f}, {cy:.4f}, {cz:.4f}) m"
    )

    # The body has no ground friction. The drive wheels grip strongly; the casters roll/swivel freely.
    # E4: mu/kp/kd/mass/fdir1 do not change with the stage.
    gazebo_mu(robot_in, "base_link", "0.01", "0.01", "1000000.0", "10.0")
    gazebo_mu(robot_in, "left_wheel_link", "100.0", "100.0", "1000000.0", "100.0")
    gazebo_mu(robot_in, "right_wheel_link", "100.0", "100.0", "1000000.0", "100.0")
    gazebo_mu(
        robot_in,
        front_wheel,
        "1.0",
        "1.0",
        "100000.0",
        "250.0",
        fdir1="",
        max_vel="0.1",
        min_depth="0.0005",
    )
    gazebo_mu(
        robot_in,
        rear_wheel,
        "1.0",
        "1.0",
        "100000.0",
        "250.0",
        fdir1="",
        max_vel="0.1",
        min_depth="0.0005",
    )

    # Stage ≥ 2: Gazebo publishes /joint_states (single source). Stage 1: this plugin is not attached —
    # the launch file runs the ROS joint_state_publisher (avoids a missing /joint_states when there is no
    # diff drive; avoids duplicating the plugin in stage 2/3).
    if stage >= 2:
        jsp_host = ET.SubElement(robot_in, "gazebo")
        jsp = ET.SubElement(
            jsp_host,
            "plugin",
            filename="libgazebo_ros_joint_state_publisher.so",
            name="joint_state_publisher",
        )
        ET.SubElement(jsp, "updateRate").text = "50"
        ET.SubElement(jsp, "jointName").text = (
            "left_wheel_joint, right_wheel_joint, "
            "front_caster_swivel_joint, front_caster_wheel_joint, "
            "rear_caster_swivel_joint, rear_caster_wheel_joint"
        )

        plugin_host = ET.SubElement(robot_in, "gazebo")
        plugin = ET.SubElement(
            plugin_host,
            "plugin",
            filename="libgazebo_ros_diff_drive.so",
            name="differential_drive_controller",
        )
        values = {
            "alwaysOn": "true",
            "updateRate": "50",
            "leftJoint": "left_wheel_joint",
            "rightJoint": "right_wheel_joint",
            "wheelSeparation": f"{WHEEL_SEPARATION:.3f}",
            "wheelDiameter": f"{2 * WHEEL_RADIUS:.3f}",
            "wheelTorque": "5.0",
            "wheelAcceleration": "20.0",
            "publishTf": "true",
            "commandTopic": "cmd_vel",
            "odometryTopic": "odom",
            "odometryFrame": "odom",
            "robotBaseFrame": "base_link",
            "publishWheelTF": "false",
            "publishWheelJointState": "false",
            "publishOdomTF": "true" if publish_odom_tf else "false",
            "odometrySource": "world",
        }
        for key, value in values.items():
            el = ET.SubElement(plugin, key)
            el.text = value
    else:
        print("stage 1: no diff drive / no gazebo joint_state_publisher plugin")

    # Add colors for the split caster files (from the source colors).
    for kind, side, src, out_name, ntri in specs:
        if src in colors:
            colors[out_name] = colors[src]
        if ntri == 0:
            print(f"warning: empty caster mesh {out_name}")

    colors = {**colors, **mesh_colors(robot_in)}

    out_urdf = PKG / "urdf" / f"robot_thi_nghiem_gazebo_stage{stage}{name_suffix}.urdf"
    out_sdf = PKG / "urdf" / f"robot_thi_nghiem_gazebo_stage{stage}{name_suffix}.sdf"

    indent(robot_in)
    out_urdf.write_text(
        "<?xml version='1.0' encoding='utf-8'?>\n" + ET.tostring(robot_in, encoding="unicode") + "\n",
        encoding="utf-8",
    )
    print(
        f"wrote {out_urdf} ({out_urdf.stat().st_size} bytes), "
        f"unique colors={len(set(colors.values()))}, publishOdomTF={publish_odom_tf}"
    )
    write_colored_sdf(out_urdf, colors, out_sdf)

    # Stage 3 ≡ the default version: keep the legacy name (without _stage) with identical content.
    if stage == 3 and not name_suffix:
        shutil.copy2(out_urdf, OUT_URDF)
        shutil.copy2(out_sdf, OUT_SDF)
        print(f"stage 3 → also writes {OUT_URDF.name} and {OUT_SDF.name}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--stage",
        type=int,
        default=3,
        choices=(1, 2, 3),
        help="1=CAD+caster, 2=+diff drive, 3=+sensors (default)",
    )
    ap.add_argument(
        "--all",
        action="store_true",
        help="Generate stages 1, 2 and 3 (ignores --stage)",
    )
    ap.add_argument(
        "--publish-odom-tf",
        type=str,
        default="true",
        choices=("true", "false"),
        help="Diff-drive publishOdomTF (false is used for odom_source:=encoder)",
    )
    ap.add_argument(
        "--camera",
        type=str,
        default="sim",
        choices=("sim", "real"),
        help="sim=Gazebo plugin; real=only mounts camera_link for realsense2_camera",
    )
    args = ap.parse_args()
    pot = args.publish_odom_tf == "true"
    if args.all:
        for s in (1, 2, 3):
            print(f"\n===== BUILD STAGE {s} =====")
            build_stage(s, publish_odom_tf=True, name_suffix="", camera_mode="sim")
        # Encoder variant: stage 3 does not publish the odom TF (encoder_sim does)
        print("\n===== BUILD STAGE 3 encoder (publishOdomTF=false) =====")
        build_stage(3, publish_odom_tf=False, name_suffix="_encoder", camera_mode="sim")
        # Hardware variant: Gazebo lidar + RealSense mount point (no openni plugin)
        print("\n===== BUILD STAGE 3 realsense (camera_mode=real) =====")
        build_stage(3, publish_odom_tf=True, name_suffix="_realsense", camera_mode="real")
    else:
        if args.camera == "real":
            if args.stage != 3:
                raise SystemExit("--camera real can only be used with --stage 3")
            suffix = "_realsense" if pot else "_realsense_encoder"
            build_stage(
                args.stage,
                publish_odom_tf=pot,
                name_suffix=suffix,
                camera_mode="real",
            )
        else:
            suffix = "" if pot else "_encoder"
            build_stage(
                args.stage,
                publish_odom_tf=pot,
                name_suffix=suffix,
                camera_mode="sim",
            )


if __name__ == "__main__":
    main()
