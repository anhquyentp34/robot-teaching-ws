#!/usr/bin/env python3
"""Generate a reference occupancy map (PGM+YAML) from config/arena.yaml — used for teaching navigation.

It does not replace the gmapping map; it writes maps/lab_arena_gt.{pgm,yaml} (path set by --out).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
DEFAULT_YAML = PKG / "config" / "arena.yaml"
# Placed inside the package (rospack find .../maps) — works on any machine after setup.
DEFAULT_OUT = PKG / "maps" / "lab_arena_gt"


def derived(cfg: dict) -> dict:
    tw = float(cfg["wall_thickness"])
    aw = float(cfg["arena_width"])
    ah = float(cfg["arena_height"])
    pt = float(cfg["partition_thickness"])
    half = tw / 2.0
    left_inner = half
    right_inner = aw - half
    bottom_inner = half
    top_inner = ah - half
    part_y0 = bottom_inner + float(cfg["corridor_clear_width"])
    part_y1 = part_y0 + pt
    part_x0 = left_inner + float(cfg["entrance_clear_width"])
    part_x1 = right_inner
    return dict(
        tw=tw,
        aw=aw,
        ah=ah,
        left_inner=left_inner,
        right_inner=right_inner,
        bottom_inner=bottom_inner,
        top_inner=top_inner,
        part_y0=part_y0,
        part_y1=part_y1,
        part_x0=part_x0,
        part_x1=part_x1,
    )


def occupied(x: float, y: float, d: dict, margin: float = 0.0) -> bool:
    """True if (x,y) lies inside a wall/partition (solid material), with an extra inflation margin."""
    tw = d["tw"]
    # Outer wall slabs (same as Gazebo boxes, centerline coords)
    # Bottom wall: |y| <= tw/2 relative to y=0, x in [-tw/2, aw+tw/2]
    if (-tw / 2.0 - margin) <= y <= (tw / 2.0 + margin) and (
        -tw / 2.0 - margin
    ) <= x <= (d["aw"] + tw / 2.0 + margin):
        return True
    if (d["ah"] - tw / 2.0 - margin) <= y <= (d["ah"] + tw / 2.0 + margin) and (
        -tw / 2.0 - margin
    ) <= x <= (d["aw"] + tw / 2.0 + margin):
        return True
    if (-tw / 2.0 - margin) <= x <= (tw / 2.0 + margin) and (
        -tw / 2.0 - margin
    ) <= y <= (d["ah"] + tw / 2.0 + margin):
        return True
    if (d["aw"] - tw / 2.0 - margin) <= x <= (d["aw"] + tw / 2.0 + margin) and (
        -tw / 2.0 - margin
    ) <= y <= (d["ah"] + tw / 2.0 + margin):
        return True
    # Partition
    if (d["part_x0"] - margin) <= x <= (d["part_x1"] + margin) and (
        d["part_y0"] - margin
    ) <= y <= (d["part_y1"] + margin):
        return True
    return False


def build(cfg_path: Path, out_prefix: Path, resolution: float = 0.02, pad: float = 0.25) -> None:
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    d = derived(cfg)
    # Bounds: outer wall extents + pad
    xmin = -d["tw"] / 2.0 - pad
    ymin = -d["tw"] / 2.0 - pad
    xmax = d["aw"] + d["tw"] / 2.0 + pad
    ymax = d["ah"] + d["tw"] / 2.0 + pad
    width = int(round((xmax - xmin) / resolution))
    height = int(round((ymax - ymin) / resolution))

    # PGM: row 0 = top of the image = y max. map_server loads it and then flips → map[0]=y min.
    # (If row 0 were written as ymin, /map would be flipped in Y.)
    pixels = bytearray(width * height)
    for j in range(height):
        y = ymax - (j + 0.5) * resolution
        for i in range(width):
            x = xmin + (i + 0.5) * resolution
            pixels[j * width + i] = 0 if occupied(x, y, d) else 254

    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    pgm = out_prefix.with_suffix(".pgm")
    yml = out_prefix.with_suffix(".yaml")
    pgm.write_bytes(
        f"P5\n{width} {height}\n255\n".encode("ascii") + bytes(pixels)
    )
    yml.write_text(
        "\n".join(
            [
                f"image: {pgm.name}",
                f"resolution: {resolution:.6f}",
                f"origin: [{xmin:.6f}, {ymin:.6f}, 0.000000]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.196",
                "",
            ]
        ),
        encoding="utf-8",
    )
    print(f"wrote {pgm} ({width}x{height} @ {resolution} m)")
    print(f"wrote {yml} origin=({xmin:.3f},{ymin:.3f})")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--yaml", type=Path, default=DEFAULT_YAML)
    p.add_argument("--out", type=Path, default=DEFAULT_OUT, help="prefix without extension")
    p.add_argument("--resolution", type=float, default=0.02)
    args = p.parse_args(argv)
    build(args.yaml, args.out, resolution=args.resolution)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
