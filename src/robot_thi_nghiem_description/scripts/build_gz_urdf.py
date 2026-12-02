#!/usr/bin/env python3
"""Build the URDF for ROS 2 Jazzy + Gazebo Harmonic (gz-sim) from the CAD robot_thi_nghiem.urdf.

Same geometry / caster / mass as the Noetic version (build_gazebo_urdf.py), but
the plugins are gz-sim ones (no more libgazebo_ros_*):
  - gz::sim::systems::DiffDrive            (stage >= 2)
  - gz::sim::systems::JointStatePublisher  (stage >= 2)
  - gpu_lidar  /scan                       (stage 3, RPLIDAR C1)
  - camera + depth_camera                  (stage 3, RealSense D436 color + depth)

Writes: urdf/robot_thi_nghiem_stage{1,2,3}.urdf (used for both RViz2 and gz-sim spawning).

  python3 scripts/build_gz_urdf.py --all
"""

import argparse
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

# Relocatable: resolve package root from this script (…/robot_thi_nghiem_description).
_SCRIPT_DIR = Path(__file__).resolve().parent
PKG = _SCRIPT_DIR.parent
_CAD_CANDIDATES = [
    PKG / "cad" / "robot_thi_nghiem.urdf",
    PKG.parent.parent / "cad" / "robot_thi_nghiem.urdf",
]
CAD = next((p for p in _CAD_CANDIDATES if p.is_file()), _CAD_CANDIDATES[0])
MESH_DIR = (PKG / "meshes").resolve()

WHEEL_RADIUS = 0.0325
WHEEL_WIDTH = 0.016
# Wheel centers are measured from the mesh, not the joint origin (wheels are offset 2.6 mm along Y).
WHEEL_SEPARATION = 0.173
FOOTPRINT_Z = WHEEL_RADIUS

# Front/rear casters (mechanically accurate structure):
#   base_link + plate 058 (FIXED)
#     -swivel(Z, low friction)-> fork 094
#       -wheel(Y, low friction)-> wheel 044+059 (FIXED together; rubber tire has floor friction)
CASTER_RADIUS = 0.019
CASTER_WIDTH = 0.016
CASTER_WHEEL_X = 0.087
CASTER_WHEEL_Z = -0.0130
CASTER_SWIVEL_X = 0.068  # center of plate 058 (plate is attached to base_link)
CASTER_SWIVEL_Z = 0.0145
CASTER_WHEEL_OFFSET_X = CASTER_WHEEL_X - CASTER_SWIVEL_X  # +0.019
CASTER_WHEEL_OFFSET_Z = CASTER_WHEEL_Z - CASTER_SWIVEL_Z  # -0.0275
CASTER_OUT = PKG / "meshes" / "casters"
CASTER_WHEEL_SOURCES = ["base_link_044.stl", "base_link_059.stl"]  # tire + hub/rim
CASTER_FORK_SOURCES = ["base_link_094.stl"]  # fork
CASTER_DISK_KEEP_ON_BASE = ["base_link_058.stl"]  # swivel-bearing plate, FIXED on the body
CASTER_HIDE_FROM_BASE = set(CASTER_WHEEL_SOURCES + CASTER_FORK_SOURCES)

# Sensors — mounting positions: no STEP files available yet (tam_nen_tang_*/tang_*_v3/
# tam_san_phu). Values are derived from the CAD mesh bbox; replace them once STEP files are available.
#   - Lidar (topmost): top of column base_link_103 z≈0.280–0.311 → z=0.305
#   - Camera D436 (tier 4 / mounting leg): front face cluster z≈0.225, x≈0.040
#     (base_link_086/031/130)
LIDAR_XYZ = (0.0, 0.0, 0.305)  # kept (no STEP yet); old = new
# RPLIDAR C1 (C1M1-R2): slamtec.com/en/c1/spec + datasheet C1 v1.0
LIDAR_MASS = 0.11  # kg (Slamtec)
LIDAR_BASE_XY = 0.0556  # m, body 55.6×55.6
LIDAR_HEIGHT = 0.0413  # m
LIDAR_SAMPLES = 500  # 5 kHz / 10 Hz → 0.72°
# ROS 2 / Nav2: scan -pi..pi (Noetic used 0..2pi).
LIDAR_MIN_ANGLE = -math.pi
LIDAR_MAX_ANGLE = math.pi
LIDAR_MIN_RANGE = 0.05  # m (70% white target)
LIDAR_MAX_RANGE = 12.0  # m; Gazebo does not simulate reflectivity → black objects are still detected up to 12 m
LIDAR_RANGE_RESOL = 0.015  # m
LIDAR_UPDATE_RATE = 10.0  # Hz typical
# ±30 mm = maximum error (datasheet). Take stddev = 15 mm ≈ half the max amplitude
# (≈ 2σ if the bound is treated as ~95%); not a distribution measured in sim.
LIDAR_NOISE_STDDEV = 0.015

CAMERA_XYZ = (0.040, 0.0, 0.225)  # kept (no STEP yet); old = new
# Intel RealSense D436 — realsenseai.com/products/d436 + retailer product page
CAMERA_SIZE = (0.025, 0.090, 0.025)  # depth×width×height; long edge along the robot's Y
CAMERA_MASS = 0.075  # kg assumed (vendor has not published the D436 mass)
# 8 Hz is enough for teaching; 30 Hz + TEB + Gazebo GUI makes the control loop miss by whole seconds on a laptop.
CAMERA_UPDATE_RATE = 8.0
# Depth horizontal FOV 87°; RGB horizontal FOV 90° (D436). The sim uses the PAL
# librealsense_gazebo_plugin (color + depth + ired1/2), not openni.
# 640×480 + 8 Hz: the laptop renders smoothly when recording demos (real device goes up to 1280×720 / 90).
CAMERA_HFOV = 1.5184  # 87° depth
CAMERA_COLOR_HFOV = 1.5708  # 90° RGB
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_NEAR = 0.28  # Min-Z ~0.28 m (retailer); datasheet also lists ~0.2 m
CAMERA_FAR = 3.0  # ideal range up to 3 m; no official max

# Mass of the original CAD body (before splitting off the casters); CoM will be updated when sensors are attached.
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
    # Do not set name: Gazebo 11 drops friction if the collision has a name attribute.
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
    # STL is in mm; origin/caster constants are in meters.
    px, py, pz = x * 0.001 - origin[0], y * 0.001 - origin[1], z * 0.001 - origin[2]
    c, s = math.cos(-yaw), math.sin(-yaw)
    rx = c * px - s * py
    ry = s * px + c * py
    return rx * 1000.0, ry * 1000.0, pz * 1000.0


def _xform_normal(nx, ny, nz, yaw):
    c, s = math.cos(-yaw), math.sin(-yaw)
    return c * nx - s * ny, s * nx + c * ny, nz


def split_caster_mesh(src_name, side, origin_m, yaw, x_min_mm, x_max_mm, out_name):
    """Split off one side of the CAD mesh and move it to the caster link origin (mm, keeping the STL scale)."""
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

    Plate 058 is not split off: it stays on base_link (body + plate = one piece).
    """
    CASTER_OUT.mkdir(parents=True, exist_ok=True)
    # Remove old caster meshes (including versions that wrongly split off plate 058).
    for old in CASTER_OUT.glob("*.stl"):
        old.unlink()

    specs = []
    for side, sign, yaw in (
        ("front", 1.0, 0.0),
        ("rear", -1.0, math.pi),
    ):
        wheel_origin = (sign * CASTER_WHEEL_X, 0.0, CASTER_WHEEL_Z)
        # Fork joint origin coincides with the center of plate 058 on base_link.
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

    base_link (+ plate 058 FIXED)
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

    # The fork rotates about the vertical axis of plate 058 (plate is attached to base).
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

    # The wheel hub rotates about the wheel axis of the fork; the tire is FIXED to the hub (same link).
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
    """Merge the meshes of all fixed joints into the parent link.

    Gazebo lumps fixed joints and then drops friction on renamed collisions.
    With no fixed joints left, the contact parameters are preserved.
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
    # fdir1="" disables the direction; fdir1=None + *wheel_link → defaults to "1 0 0".
    if fdir1:
        fdir = ET.SubElement(gazebo, "fdir1")
        fdir.text = fdir1
    elif fdir1 is None and link.endswith("wheel_link"):
        fdir = ET.SubElement(gazebo, "fdir1")
        fdir.text = "1 0 0"


def mesh_colors(robot):
    """Map mesh basename -> rgba (string as in the URDF)."""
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
        # For split caster meshes: also map the original source name if it appears in the file name.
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
    """Frame lidar_link + sensor gpu_lidar (gz-sim) → /scan (RPLIDAR C1).

    The shape comes from the CAD mesh on base_link — no duplicate visual is added.
    Parameter source: slamtec.com/en/c1/spec, C1 datasheet v1.0.
    """
    ixx, iyy, izz = box_inertia(LIDAR_MASS, LIDAR_BASE_XY, LIDAR_BASE_XY, LIDAR_HEIGHT)
    link = ET.SubElement(robot, "link", name="lidar_link")
    link.append(inertial(LIDAR_MASS, ixx, iyy, izz))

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
    sensor = ET.SubElement(gazebo, "sensor", type="gpu_lidar", name="lidar_sensor")
    ET.SubElement(sensor, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(sensor, "topic").text = "scan"
    ET.SubElement(sensor, "gz_frame_id").text = "lidar_link"
    ET.SubElement(sensor, "update_rate").text = f"{LIDAR_UPDATE_RATE:.1f}"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "visualize").text = "false"
    lidar = ET.SubElement(sensor, "lidar")
    scan = ET.SubElement(lidar, "scan")
    horiz = ET.SubElement(scan, "horizontal")
    ET.SubElement(horiz, "samples").text = str(LIDAR_SAMPLES)
    ET.SubElement(horiz, "resolution").text = "1"
    ET.SubElement(horiz, "min_angle").text = f"{LIDAR_MIN_ANGLE:.8f}"
    ET.SubElement(horiz, "max_angle").text = f"{LIDAR_MAX_ANGLE:.8f}"
    vert = ET.SubElement(scan, "vertical")
    ET.SubElement(vert, "samples").text = "1"
    ET.SubElement(vert, "resolution").text = "1"
    ET.SubElement(vert, "min_angle").text = "0"
    ET.SubElement(vert, "max_angle").text = "0"
    rng = ET.SubElement(lidar, "range")
    ET.SubElement(rng, "min").text = f"{LIDAR_MIN_RANGE}"
    ET.SubElement(rng, "max").text = f"{LIDAR_MAX_RANGE}"
    ET.SubElement(rng, "resolution").text = f"{LIDAR_RANGE_RESOL}"
    noise = ET.SubElement(lidar, "noise")
    ET.SubElement(noise, "type").text = "gaussian"
    ET.SubElement(noise, "mean").text = "0.0"
    ET.SubElement(noise, "stddev").text = f"{LIDAR_NOISE_STDDEV}"
    return LIDAR_XYZ


def _add_optical_child(robot, parent_link, frame_name, optical_name, y_offset=0.0):
    """Frame link (x forward, like camera_link) + optical link (ROS optical rpy) attached to the parent."""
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


def _gz_camera_sensor(parent, name, sensor_type, topic, frame, hfov, fmt, y_offset=0.0):
    sensor = ET.SubElement(parent, "sensor", type=sensor_type, name=name)
    ET.SubElement(sensor, "pose").text = f"0 {y_offset:.4f} 0 0 0 0"
    ET.SubElement(sensor, "topic").text = topic
    ET.SubElement(sensor, "gz_frame_id").text = frame
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = f"{CAMERA_UPDATE_RATE:.1f}"
    ET.SubElement(sensor, "visualize").text = "false"
    cam_el = ET.SubElement(sensor, "camera")
    ET.SubElement(cam_el, "horizontal_fov").text = f"{hfov}"
    img = ET.SubElement(cam_el, "image")
    ET.SubElement(img, "width").text = str(CAMERA_WIDTH)
    ET.SubElement(img, "height").text = str(CAMERA_HEIGHT)
    ET.SubElement(img, "format").text = fmt
    clip = ET.SubElement(cam_el, "clip")
    ET.SubElement(clip, "near").text = f"{CAMERA_NEAR}"
    ET.SubElement(clip, "far").text = f"{CAMERA_FAR}"
    return sensor


def add_camera(robot):
    """Mount camera_link on the base + 2 gz-sim sensors: color and depth (D436).

    gz topics (bridged to ROS with the same names):
      camera/color/image_raw, camera/color/camera_info
      camera/depth/image_raw, camera/depth/camera_info, camera/depth/image_raw/points

    Image/points frame = x-forward frame (camera_*_frame), NOT optical — gz publishes
    the point cloud in the sensor frame (x forward); the optical frames are still in TF for RViz.
    """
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

    _add_optical_child(robot, "camera_link", "camera_depth_frame", "camera_depth_optical_frame")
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

    gazebo = ET.SubElement(robot, "gazebo", reference="camera_link")
    _gz_camera_sensor(
        gazebo, "camera_color", "camera", "camera/color/image_raw",
        "camera_color_frame", CAMERA_COLOR_HFOV, "R8G8B8", 0.015,
    )
    _gz_camera_sensor(
        gazebo, "camera_depth", "depth_camera", "camera/depth/image_raw",
        "camera_depth_frame", CAMERA_HFOV, "R_FLOAT32", 0.0,
    )
    return CAMERA_XYZ


def _gz_plugin(host, filename, name):
    return ET.SubElement(host, "plugin", filename=filename, name=name)


def build_stage(stage: int):
    if stage not in (1, 2, 3):
        raise SystemExit(f"--stage must be 1|2|3, got {stage}")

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
    # The body box sits on the ground; the bottom of the drive wheels/casters is at z = -0.0325.
    add_box(base, "0 0 0.15", "0.16 0.14 0.26")

    colors = mesh_colors(robot_in)
    removed = hide_caster_meshes_from_base(base, colors)
    base_meshes = {
        Path(m.get("filename")).name
        for m in base.iter("mesh")
        if m.get("filename")
    }
    for disk in CASTER_DISK_KEEP_ON_BASE:
        if disk not in base_meshes:
            raise SystemExit(f"plate {disk} must be on base_link (body + plate are one piece)")

    specs = prepare_caster_meshes()
    print(f"caster meshes prepared: {len(specs)} parts; removed from base: {sorted(set(removed))}")

    front_wheel = add_caster_assembly(robot_in, "front_caster", 1.0, colors)
    rear_wheel = add_caster_assembly(robot_in, "rear_caster", -1.0, colors)

    robot_in.insert(0, ET.Comment(
        " Generated by scripts/build_gz_urdf.py (Jazzy / gz-sim). Do not edit by hand. "
    ))

    fixed = [j.get("name") for j in robot_in.findall("joint") if j.get("type") == "fixed"]
    if fixed:
        raise SystemExit(f"fixed joints remain (before attaching sensors): {fixed}")

    if stage >= 3:
        add_lidar(robot_in)
        add_camera(robot_in)
        print(f"sensors: lidar@{LIDAR_XYZ} camera@{CAMERA_XYZ}")
    else:
        print(f"stage {stage}: no lidar/camera attached")

    # The body has no ground friction. Drive wheels grip strongly; casters roll/swivel freely.
    gazebo_mu(robot_in, "base_link", "0.01", "0.01", "1000000.0", "10.0")
    gazebo_mu(robot_in, "left_wheel_link", "100.0", "100.0", "1000000.0", "100.0")
    gazebo_mu(robot_in, "right_wheel_link", "100.0", "100.0", "1000000.0", "100.0")
    for cw in (front_wheel, rear_wheel):
        gazebo_mu(
            robot_in, cw, "1.0", "1.0", "100000.0", "250.0",
            fdir1="", max_vel="0.1", min_depth="0.0005",
        )

    if stage >= 2:
        # Stage >= 2: gz publishes joint_state (single source). Stage 1: ROS joint_state_publisher.
        host = ET.SubElement(robot_in, "gazebo")
        jsp = _gz_plugin(
            host,
            "gz-sim-joint-state-publisher-system",
            "gz::sim::systems::JointStatePublisher",
        )
        for j in (
            "left_wheel_joint", "right_wheel_joint",
            "front_caster_swivel_joint", "front_caster_wheel_joint",
            "rear_caster_swivel_joint", "rear_caster_wheel_joint",
        ):
            ET.SubElement(jsp, "joint_name").text = j

        host = ET.SubElement(robot_in, "gazebo")
        dd = _gz_plugin(host, "gz-sim-diff-drive-system", "gz::sim::systems::DiffDrive")
        values = {
            "left_joint": "left_wheel_joint",
            "right_joint": "right_wheel_joint",
            "wheel_separation": f"{WHEEL_SEPARATION:.3f}",
            "wheel_radius": f"{WHEEL_RADIUS:.4f}",
            "odom_publish_frequency": "50",
            "topic": "cmd_vel",
            "odom_topic": "odom",
            "tf_topic": "tf",
            "frame_id": "odom",
            "child_frame_id": "base_link",
            "max_linear_acceleration": "1.0",
            "max_angular_acceleration": "2.0",
        }
        for key, value in values.items():
            ET.SubElement(dd, key).text = value
    else:
        print("stage 1: no diff drive / no gz joint_state_publisher")

    out_urdf = PKG / "urdf" / f"robot_thi_nghiem_stage{stage}.urdf"
    indent(robot_in)
    out_urdf.write_text(
        "<?xml version='1.0' encoding='utf-8'?>\n" + ET.tostring(robot_in, encoding="unicode") + "\n",
        encoding="utf-8",
    )
    print(f"wrote {out_urdf} ({out_urdf.stat().st_size} bytes)")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stage", type=int, default=3, choices=(1, 2, 3))
    ap.add_argument("--all", action="store_true", help="Generate stages 1, 2, 3")
    args = ap.parse_args()
    if args.all:
        for s in (1, 2, 3):
            print(f"\n===== BUILD STAGE {s} =====")
            build_stage(s)
    else:
        build_stage(args.stage)


if __name__ == "__main__":
    main()
