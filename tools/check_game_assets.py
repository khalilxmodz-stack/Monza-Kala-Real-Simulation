#!/usr/bin/env python3
"""Validate generated KMSH runtime assets and their source reports."""
import argparse
import json
import struct
from pathlib import Path

HEADER = struct.Struct("<4sHHI")
PART = struct.Struct("<16s8I3f")


def validate_mesh(path: Path, expected_parts: int):
    raw = path.read_bytes()
    if len(raw) < HEADER.size:
        raise ValueError(f"{path}: truncated KMSH header")
    magic, version, count, table = HEADER.unpack_from(raw)
    if magic != b"KMSH" or version != 1 or count != expected_parts:
        raise ValueError(f"{path}: unexpected KMSH header {(magic, version, count)}")
    if table > len(raw) or count * PART.size > len(raw) - table:
        raise ValueError(f"{path}: part table outside file")
    triangles = 0
    for index in range(count):
        (name, material, vertices, indices, vertex_offset, index_offset,
         vertex_bytes, index_bytes, _flags, _px, _py, _pz) = PART.unpack_from(
            raw, table + index * PART.size)
        if vertices == 0 or vertices > 65535 or indices == 0 or indices % 3:
            raise ValueError(f"{path}: invalid geometry counts in part {index}")
        if vertex_bytes != vertices * 32 or index_bytes != indices * 2:
            raise ValueError(f"{path}: invalid byte sizes in part {index}")
        if vertex_offset > len(raw) or vertex_bytes > len(raw) - vertex_offset:
            raise ValueError(f"{path}: vertex data outside file in part {index}")
        if index_offset > len(raw) or index_bytes > len(raw) - index_offset:
            raise ValueError(f"{path}: index data outside file in part {index}")
        values = struct.unpack_from("<" + "H" * indices, raw, index_offset)
        if max(values) >= vertices:
            raise ValueError(f"{path}: index exceeds vertex count in part {index}")
        triangles += indices // 3
    return {"bytes": len(raw), "parts": count, "triangles": triangles}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--buggy-mesh", type=Path, required=True)
    parser.add_argument("--buggy-report", type=Path, required=True)
    parser.add_argument("--track-mesh", type=Path, required=True)
    parser.add_argument("--track-report", type=Path, required=True)
    args = parser.parse_args()

    buggy_report = json.loads(args.buggy_report.read_text(encoding="utf-8"))
    track_report = json.loads(args.track_report.read_text(encoding="utf-8"))
    if not buggy_report.get("skin_baked"):
        raise ValueError("buggy GLB skin was not baked into the KMSH mesh")
    if not buggy_report.get("wheel_geometry_split"):
        raise ValueError("buggy wheel geometry was not split for runtime wheel animation")
    wheel_triangles = buggy_report.get("wheel_triangles", {})
    if any(wheel_triangles.get(side, 0) < 100 for side in ("FL", "FR", "RL", "RR")):
        raise ValueError(f"one or more animated wheels are missing triangles: {wheel_triangles}")
    if buggy_report.get("coordinate_basis") != "engine=(-source_Z,source_Y,source_X)":
        raise ValueError("buggy forward/up axis conversion is missing")
    if not 5.0 <= buggy_report.get("length_m", 0.0) <= 7.0:
        raise ValueError("buggy visual length is outside expected 5-7 metre range")
    if track_report.get("collision_grid_width") != 128:
        raise ValueError("track heightfield is not 128 cells wide")
    if track_report.get("collision_valid_cells", 0) < 819:
        raise ValueError("track collision heightfield has too few valid cells")

    buggy = validate_mesh(args.buggy_mesh, buggy_report["part_count"])
    track = validate_mesh(args.track_mesh, track_report["part_count"])
    if track["parts"] != 8 or track["triangles"] < 400000:
        raise ValueError(f"unexpected Ahvenisto track geometry: {track}")
    print(json.dumps({
        "buggy": buggy,
        "buggy_dimensions_m": {
            "length": buggy_report["length_m"],
            "width": buggy_report["width_m"],
            "height": buggy_report["height_m"],
        },
        "skin_baked": True,
        "wheel_geometry_split": True,
        "wheel_triangles": wheel_triangles,
        "track": track,
        "collision_grid": {
            "width": track_report["collision_grid_width"],
            "height": track_report["collision_grid_height"],
            "valid_cells": track_report["collision_valid_cells"],
            "upward_triangles": track_report["collision_upward_triangles"],
        },
    }, indent=2))


if __name__ == "__main__":
    main()
