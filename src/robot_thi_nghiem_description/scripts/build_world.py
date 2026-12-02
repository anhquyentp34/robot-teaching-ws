#!/usr/bin/env python3
"""Generate worlds/lab_arena.sdf (gz-sim / Gazebo Harmonic, SDF 1.9) from config/arena.yaml.

  python3 scripts/build_world.py
  python3 scripts/build_world.py --yaml config/arena_obstacles.yaml --out worlds/lab_arena_obstacles.sdf

The generated world is committed (users do not need to rerun this) — only run it after changing arena.yaml.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

try:
    import yaml
except ImportError as exc:  # pragma: no cover
    raise SystemExit("Need PyYAML (python3-yaml)") from exc

PKG = Path(__file__).resolve().parents[1]
DEFAULT_YAML = PKG / "config" / "arena.yaml"
DEFAULT_OUT = PKG / "worlds" / "lab_arena.sdf"


def load_cfg(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    required = [
        "arena_width",
        "arena_height",
        "wall_thickness",
        "corridor_clear_width",
        "entrance_clear_width",
        "partition_thickness",
        "wall_height",
        "spawn_x",
        "spawn_y",
        "spawn_yaw",
    ]
    missing = [k for k in required if k not in cfg]
    if missing:
        raise SystemExit(f"arena.yaml is missing keys: {missing}")
    return cfg


def derived(cfg: dict) -> dict:
    """Compute wall / partition faces from the centerlines + clear widths."""
    tw = float(cfg["wall_thickness"])
    ht = float(cfg["wall_height"])
    aw = float(cfg["arena_width"])
    ah = float(cfg["arena_height"])
    pt = float(cfg["partition_thickness"])
    half = tw / 2.0

    left_inner = half
    right_inner = aw - half
    bottom_inner = half
    top_inner = ah - half

    part_y_bottom = bottom_inner + float(cfg["corridor_clear_width"])
    part_y_top = part_y_bottom + pt
    part_x_left = left_inner + float(cfg["entrance_clear_width"])
    part_x_right = right_inner

    return {
        "tw": tw,
        "ht": ht,
        "aw": aw,
        "ah": ah,
        "pt": pt,
        "half": half,
        "left_inner": left_inner,
        "right_inner": right_inner,
        "bottom_inner": bottom_inner,
        "top_inner": top_inner,
        "part_y_bottom": part_y_bottom,
        "part_y_top": part_y_top,
        "part_y_center": 0.5 * (part_y_bottom + part_y_top),
        "part_x_left": part_x_left,
        "part_x_right": part_x_right,
        "part_x_center": 0.5 * (part_x_left + part_x_right),
        "part_length": part_x_right - part_x_left,
        "spawn_x": float(cfg["spawn_x"]),
        "spawn_y": float(cfg["spawn_y"]),
        "spawn_yaw": float(cfg["spawn_yaw"]),
    }


def static_box_model(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    ambient: str,
    diffuse: str,
) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.6f} {cy:.6f} {cz:.6f} 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>
          <material>
            <ambient>{ambient}</ambient>
            <diffuse>{diffuse}</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def render_sdf(d: dict, obstacles: list | None = None, world_name: str = "lab_arena") -> str:
    """SDF 1.9 for gz-sim: outer walls (blue-gray) + partition (orange) — collision + visual."""
    tw, ht, aw, ah = d["tw"], d["ht"], d["aw"], d["ah"]
    half = d["half"]
    # Horizontal walls span the full outer width (including corners): length = arena_width + wall_thickness
    wall_len_x = aw + tw
    wall_len_y = ah + tw
    zc = ht / 2.0

    # Outer walls and partition use different colors for visibility.
    wall_a, wall_d = "0.45 0.50 0.55 1", "0.55 0.60 0.65 1"
    part_a, part_d = "0.85 0.45 0.15 1", "0.95 0.55 0.20 1"
    obs_a, obs_d = "0.85 0.15 0.05 1", "0.95 0.25 0.08 1"

    parts = []
    # Bottom wall (centerline y=0), top wall (centerline y=ah)
    parts.append(
        static_box_model(
            "wall_bottom", aw / 2.0, 0.0, zc, wall_len_x, tw, ht, wall_a, wall_d
        )
    )
    parts.append(
        static_box_model(
            "wall_top", aw / 2.0, ah, zc, wall_len_x, tw, ht, wall_a, wall_d
        )
    )
    # Left wall (centerline x=0), right wall (centerline x=aw)
    parts.append(
        static_box_model(
            "wall_left", 0.0, ah / 2.0, zc, tw, wall_len_y, ht, wall_a, wall_d
        )
    )
    parts.append(
        static_box_model(
            "wall_right", aw, ah / 2.0, zc, tw, wall_len_y, ht, wall_a, wall_d
        )
    )
    # Horizontal partition
    if d["part_length"] <= 0:
        raise SystemExit(
            f"partition length <= 0 ({d['part_length']:.4f}); check arena.yaml"
        )
    parts.append(
        static_box_model(
            "partition",
            d["part_x_center"],
            d["part_y_center"],
            zc,
            d["part_length"],
            d["pt"],
            ht,
            part_a,
            part_d,
        )
    )

    for i, obs in enumerate(obstacles or []):
        name = str(obs.get("name") or f"obs_{i+1}")
        pose = obs.get("pose") or [0.0, 0.0]
        size = obs.get("size") or [0.15, 0.15, 0.50]
        if len(pose) < 2 or len(size) < 3:
            raise SystemExit(f"obstacle {name}: requires pose=[x,y] and size=[sx,sy,sz]")
        sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
        ox, oy = float(pose[0]), float(pose[1])
        parts.append(
            static_box_model(name, ox, oy, sz / 2.0, sx, sy, sz, obs_a, obs_d)
        )

    models = "\n".join(parts)
    n_obs = len(obstacles or [])
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.81</gravity>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Generated by scripts/build_world.py from config/arena.yaml — do not edit by hand. -->
    <!-- Wall centerlines: x=0, x={aw}, y=0, y={ah}; thickness={tw}; height={ht}. -->
    <!-- Clear interior: x in [{half},{aw - half}], y in [{half},{ah - half}]. -->
    <!-- Partition: y in [{d['part_y_bottom']:.3f},{d['part_y_top']:.3f}], x in [{d['part_x_left']:.3f},{d['part_x_right']:.3f}]. -->
    <!-- Suggested spawn: ({d['spawn_x']}, {d['spawn_y']}, yaw={d['spawn_yaw']}). -->
    <!-- Obstacles: {n_obs} (see obstacles in the arena yaml). -->

{models}  </world>
</sdf>
"""


def build(yaml_path: Path, out_path: Path) -> dict:
    cfg = load_cfg(yaml_path)
    d = derived(cfg)
    text = render_sdf(
        d, obstacles=cfg.get("obstacles") or [], world_name=out_path.stem
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(text, encoding="utf-8")
    print(f"wrote {out_path} ({out_path.stat().st_size} bytes)")
    print(
        "derived: inner "
        f"x=[{d['left_inner']:.3f},{d['right_inner']:.3f}] "
        f"y=[{d['bottom_inner']:.3f},{d['top_inner']:.3f}]; "
        f"partition y=[{d['part_y_bottom']:.3f},{d['part_y_top']:.3f}] "
        f"x=[{d['part_x_left']:.3f},{d['part_x_right']:.3f}]; "
        f"spawn=({d['spawn_x']},{d['spawn_y']},{d['spawn_yaw']})"
    )
    return d


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--yaml", type=Path, default=DEFAULT_YAML)
    p.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = p.parse_args(argv)
    if not args.yaml.is_file():
        print(f"missing {args.yaml}", file=sys.stderr)
        return 1
    build(args.yaml, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
