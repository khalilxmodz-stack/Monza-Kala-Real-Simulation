#!/usr/bin/env python3
"""Bake the new buggy GLB skin, track mesh and a fast track-height grid."""
from __future__ import annotations

import argparse
import json
import math
import re
import struct
import sys
from pathlib import Path

from glb_to_kmesh import AssetError, collect, ident, mul, node_matrix, point, normal, read_glb, tris

HEADER = struct.Struct("<4sHHI")
PART = struct.Struct("<16s8I3f")
VERTEX = struct.Struct("<8f")
COMPONENTS = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2),
              5123: ("H", 2), 5125: ("I", 4), 5126: ("f", 4)}
TYPE_COUNTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
GRID = 128


def read_accessor(doc, binary, index):
    try:
        accessor = doc["accessors"][index]
        view = doc["bufferViews"][accessor["bufferView"]]
    except (IndexError, KeyError) as exc:
        raise AssetError(f"invalid accessor {index}") from exc
    if "sparse" in accessor:
        raise AssetError("sparse accessors are unsupported")
    ctype = accessor["componentType"]
    if ctype not in COMPONENTS or accessor["type"] not in TYPE_COUNTS:
        raise AssetError(f"unsupported accessor {index}")
    fmt, size = COMPONENTS[ctype]
    count = TYPE_COUNTS[accessor["type"]]
    element = size * count
    stride = view.get("byteStride", element)
    base = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    rows = accessor.get("count", 0)
    if stride < element or base + max(0, rows - 1) * stride + element > len(binary):
        raise AssetError(f"accessor {index} is outside the GLB buffer")
    result = []
    for row in range(rows):
        values = struct.unpack_from("<" + fmt * count, binary, base + row * stride)
        if accessor.get("normalized") and ctype != 5126:
            if ctype in (5120, 5122):
                bits = size * 8
                values = tuple(max(-1.0, value / ((1 << (bits - 1)) - 1)) for value in values)
            else:
                values = tuple(value / ((1 << (size * 8)) - 1) for value in values)
        result.append(values[0] if count == 1 else tuple(float(value) for value in values))
    return result


def transform_vector(matrix, vector):
    x, y, z = vector
    out = (matrix[0] * x + matrix[4] * y + matrix[8] * z,
           matrix[1] * x + matrix[5] * y + matrix[9] * z,
           matrix[2] * x + matrix[6] * y + matrix[10] * z)
    length = math.sqrt(sum(value * value for value in out))
    return tuple(value / length for value in out) if length > 1e-9 else (0.0, 1.0, 0.0)


def collect_world_nodes(doc):
    nodes = doc.get("nodes", [])
    worlds = [None] * len(nodes)
    parents = {}
    for index, node in enumerate(nodes):
        for child in node.get("children", []):
            parents[child] = index

    def visit(index, parent):
        if index < 0 or index >= len(nodes):
            raise AssetError(f"invalid node {index}")
        world = mul(parent, node_matrix(nodes[index]))
        worlds[index] = world
        for child in nodes[index].get("children", []):
            visit(child, world)

    scenes = doc.get("scenes", [])
    scene_index = doc.get("scene", 0)
    if scenes and 0 <= scene_index < len(scenes):
        roots = scenes[scene_index].get("nodes", [])
    else:
        roots = [i for i in range(len(nodes)) if i not in parents]
    for root in roots:
        visit(root, ident())
    return worlds


def collect_skinned_vehicle(doc, binary):
    nodes = doc.get("nodes", [])
    meshes = doc.get("meshes", [])
    worlds = collect_world_nodes(doc)
    parents = {}
    for node_index, node in enumerate(nodes):
        for child in node.get("children", []):
            parents[child] = node_index

    wheel_sides = ("FL", "FR", "RL", "RR")
    side_pattern = re.compile(r"(?:^|_)(FL|FR|RL|RR)(?:_|$)")

    def wheel_owner(node_index):
        current = node_index
        while current is not None:
            match = side_pattern.search(nodes[current].get("name", ""))
            if match:
                return wheel_sides.index(match.group(1))
            current = parents.get(current)
        return -1

    wheel_centers = []
    for side in wheel_sides:
        root_index = next((i for i, node in enumerate(nodes)
                           if node.get("name", "").startswith(f"Bone_wheel_{side}_")), None)
        if root_index is None or worlds[root_index] is None:
            raise AssetError(f"vehicle model is missing the {side} wheel joint")
        wheel_centers.append(point(worlds[root_index], (0.0, 0.0, 0.0)))

    skin_matrices = []
    skin_joint_owners = []
    for skin in doc.get("skins", []):
        joints = skin.get("joints", [])
        ibms = read_accessor(doc, binary, skin["inverseBindMatrices"])
        if len(ibms) != len(joints):
            raise AssetError("skin inverse-bind matrix count does not match joint count")
        matrices = []
        for joint, ibm in zip(joints, ibms):
            if joint >= len(worlds) or worlds[joint] is None:
                raise AssetError("skin references a joint outside the active scene")
            matrices.append(mul(worlds[joint], list(ibm)))
        skin_matrices.append(matrices)
        skin_joint_owners.append([wheel_owner(joint) for joint in joints])

    items = []
    for node_index, node in enumerate(nodes):
        if "mesh" not in node or worlds[node_index] is None:
            continue
        mesh_index = node["mesh"]
        if mesh_index < 0 or mesh_index >= len(meshes):
            raise AssetError("vehicle node references a missing mesh")
        skin_index = node.get("skin")
        matrices = skin_matrices[skin_index] if skin_index is not None else None
        joint_owners = skin_joint_owners[skin_index] if skin_index is not None else None
        for primitive in meshes[mesh_index].get("primitives", []):
            attributes = primitive.get("attributes", {})
            if "POSITION" not in attributes:
                continue
            source_positions = read_accessor(doc, binary, attributes["POSITION"])
            source_normals = read_accessor(doc, binary, attributes["NORMAL"]) if "NORMAL" in attributes else None
            source_uvs = read_accessor(doc, binary, attributes["TEXCOORD_0"]) if "TEXCOORD_0" in attributes else [(0.0, 0.0)] * len(source_positions)
            if matrices is not None:
                if "JOINTS_0" not in attributes or "WEIGHTS_0" not in attributes:
                    raise AssetError("skinned vehicle primitive is missing JOINTS_0 or WEIGHTS_0")
                joint_rows = read_accessor(doc, binary, attributes["JOINTS_0"])
                weight_rows = read_accessor(doc, binary, attributes["WEIGHTS_0"])
            else:
                joint_rows = weight_rows = None
            positions = []
            normals = []
            wheel_weights = []
            for vertex_index, position in enumerate(source_positions):
                if matrices is not None:
                    weights = weight_rows[vertex_index]
                    joints = joint_rows[vertex_index]
                    weight_sum = sum(max(0.0, float(weight)) for weight in weights)
                    scores = [0.0, 0.0, 0.0, 0.0]
                    if weight_sum <= 1e-8:
                        wheel_weights.append((0.0, 0.0, 0.0, 0.0))
                        world_position = point(worlds[node_index], position)
                        world_normal = normal(worlds[node_index], source_normals[vertex_index]) if source_normals else (0.0, 1.0, 0.0)
                    else:
                        p = [0.0, 0.0, 0.0]
                        n = [0.0, 0.0, 0.0]
                        for joint_slot in range(4):
                            weight = max(0.0, float(weights[joint_slot])) / weight_sum
                            if weight <= 0.0:
                                continue
                            joint_id = int(joints[joint_slot])
                            if joint_id >= len(matrices):
                                raise AssetError("vertex joint index exceeds its skin")
                            matrix = matrices[joint_id]
                            owner = joint_owners[joint_id]
                            if owner >= 0:
                                scores[owner] += weight
                            transformed = point(matrix, position)
                            for axis in range(3):
                                p[axis] += transformed[axis] * weight
                            if source_normals:
                                transformed_normal = transform_vector(matrix, source_normals[vertex_index])
                                for axis in range(3):
                                    n[axis] += transformed_normal[axis] * weight
                        world_position = tuple(p)
                        wheel_weights.append(tuple(scores))
                        n_len = math.sqrt(sum(value * value for value in n))
                        world_normal = tuple(value / n_len for value in n) if n_len > 1e-9 else (0.0, 1.0, 0.0)
                else:
                    wheel_weights.append((0.0, 0.0, 0.0, 0.0))
                    world_position = point(worlds[node_index], position)
                    world_normal = normal(worlds[node_index], source_normals[vertex_index]) if source_normals else (0.0, 1.0, 0.0)
                positions.append(world_position)
                normals.append(world_normal)
            raw_indices = read_accessor(doc, binary, primitive["indices"]) if "indices" in primitive else list(range(len(positions)))
            faces = tris([int(value) for value in raw_indices], primitive.get("mode", 4))
            if source_normals is None:
                sums = [[0.0, 0.0, 0.0] for _ in positions]
                for a, b, c in faces:
                    u = [positions[b][k] - positions[a][k] for k in range(3)]
                    v = [positions[c][k] - positions[a][k] for k in range(3)]
                    face_normal = (u[1] * v[2] - u[2] * v[1],
                                   u[2] * v[0] - u[0] * v[2],
                                   u[0] * v[1] - u[1] * v[0])
                    for vertex in (a, b, c):
                        for axis in range(3):
                            sums[vertex][axis] += face_normal[axis]
                normals = []
                for value in sums:
                    length = math.sqrt(sum(component * component for component in value)) or 1.0
                    normals.append(tuple(component / length for component in value))
            material = int(primitive.get("material", 0))
            materials = doc.get("materials", [])
            material_name = materials[material].get("name", "Material") if material < len(materials) else "Material"
            items.append({
                "name": meshes[mesh_index].get("name", node.get("name", f"mesh_{mesh_index}")),
                "material": material,
                "matname": material_name,
                "pos": positions,
                "normal": normals,
                "uv": [tuple(float(x) for x in uv[:2]) for uv in source_uvs],
                "wheel_weights": wheel_weights,
                "faces": faces,
            })
    if not items:
        raise AssetError("vehicle GLB has no skinned mesh primitives in its active scene")
    return items, wheel_centers


def make_vehicle_parts(items, scale, wheel_centers):
    points = [position for item in items for position in item["pos"]]
    min_x = min(position[0] for position in points)
    max_x = max(position[0] for position in points)
    min_y = min(position[1] for position in points)
    max_y = max(position[1] for position in points)
    min_z = min(position[2] for position in points)
    max_z = max(position[2] for position in points)
    center_forward = (min_x + max_x) * 0.5
    center_lateral = (min_z + max_z) * 0.5
    parts = []
    wheel_triangles = [0, 0, 0, 0]

    def engine_point(position):
        return (-(position[2] - center_lateral) * scale,
                (position[1] - min_y) * scale,
                (position[0] - center_forward) * scale)

    def build_part(item, name, faces, pivot=(0.0, 0.0, 0.0)):
        vertices = []
        indices = []
        remap = {}
        for face in faces:
            for vertex_index in face:
                if vertex_index not in remap:
                    position = engine_point(item["pos"][vertex_index])
                    position = tuple(position[axis] - pivot[axis] for axis in range(3))
                    nx, ny, nz = item["normal"][vertex_index]
                    uv = item["uv"][vertex_index]
                    remap[vertex_index] = len(vertices)
                    vertices.append((position[0], position[1], position[2],
                                     -nz, ny, nx, uv[0], uv[1]))
                indices.append(remap[vertex_index])
        if not vertices or not indices:
            return
        parts.append({
            "name": name,
            "material": item["material"],
            "matname": item["matname"],
            "vertices": vertices,
            "indices": indices,
            "pivot": pivot,
        })

    wheel_pivots = [engine_point(center) for center in wheel_centers]
    for item_index, item in enumerate(items):
        body_faces = []
        split_faces = [[] for _ in range(4)]
        for face in item["faces"]:
            scores = [0.0, 0.0, 0.0, 0.0]
            owned_vertices = [0, 0, 0, 0]
            for vertex_index in face:
                weights = item["wheel_weights"][vertex_index]
                for side in range(4):
                    scores[side] += weights[side]
                best_side = max(range(4), key=lambda side: weights[side])
                if weights[best_side] >= 0.55:
                    owned_vertices[best_side] += 1
            best_side = max(range(4), key=lambda side: scores[side])
            if scores[best_side] >= 1.50 and owned_vertices[best_side] >= 2:
                split_faces[best_side].append(face)
                wheel_triangles[best_side] += 1
            else:
                body_faces.append(face)

        if body_faces:
            build_part(item, f"Buggy_{item_index:02d}", body_faces)
        for side, label in enumerate(("FL", "FR", "RL", "RR")):
            if split_faces[side]:
                build_part(
                    item, f"Wheel_{label}_{item_index:02d}",
                    split_faces[side], wheel_pivots[side])

    if min(wheel_triangles) < 100:
        raise AssetError(f"wheel skin split is incomplete: {wheel_triangles}")

    front_axle_z = sum(wheel_pivots[index][2] for index in (0, 1)) * 0.5
    rear_axle_z = sum(wheel_pivots[index][2] for index in (2, 3)) * 0.5
    left_track_x = (wheel_pivots[0][0] + wheel_pivots[2][0]) * 0.5
    right_track_x = (wheel_pivots[1][0] + wheel_pivots[3][0]) * 0.5
    metrics = {
        "coordinate_basis": "engine=(-source_Z,source_Y,source_X)",
        "skin_baked": True,
        "wheel_geometry_split": True,
        "wheel_triangles": dict(zip(("FL", "FR", "RL", "RR"), wheel_triangles)),
        "wheelbase_m": abs(front_axle_z - rear_axle_z),
        "track_width_m": abs(left_track_x - right_track_x),
        "visual_scale": scale,
        "length_m": (max_x - min_x) * scale,
        "width_m": (max_z - min_z) * scale,
        "height_m": (max_y - min_y) * scale,
        "center_forward_source_m": center_forward,
        "center_lateral_source_m": center_lateral,
    }
    return parts, metrics


def make_track_parts(items, scale_xz, scale_y):
    points = [position for item in items for position in item["pos"]]
    min_x = min(position[0] for position in points)
    max_x = max(position[0] for position in points)
    min_y = min(position[1] for position in points)
    max_y = max(position[1] for position in points)
    min_z = min(position[2] for position in points)
    max_z = max(position[2] for position in points)
    center_x = (min_x + max_x) * 0.5
    center_z = (min_z + max_z) * 0.5
    transformed = []
    for item in items:
        vertices = []
        for position, nrm, uv in zip(item["pos"], item["normal"], item["uv"]):
            p = ((position[0] - center_x) * scale_xz,
                 (position[1] - min_y) * scale_y,
                 (position[2] - center_z) * scale_xz)
            n = (nrm[0] / scale_xz, nrm[1] / scale_y, nrm[2] / scale_xz)
            length = math.sqrt(sum(value * value for value in n)) or 1.0
            n = tuple(value / length for value in n)
            vertices.append(tuple(p) + tuple(n) + tuple(uv))
        indices = [vertex for face in item["faces"] for vertex in face]
        transformed.append({
            "name": f"Map_{len(transformed):02d}",
            "material": item["material"],
            "matname": item["matname"],
            "vertices": vertices,
            "indices": indices,
            "pivot": (0.0, 0.0, 0.0),
        })
    metrics = {
        "map_scale_xz": scale_xz,
        "map_scale_y": scale_y,
        "width_m": (max_x - min_x) * scale_xz,
        "depth_m": (max_z - min_z) * scale_xz,
        "height_m": (max_y - min_y) * scale_y,
        "center_source": [center_x, min_y, center_z],
        "bounds_m": {
            "min": [-(max_x - min_x) * scale_xz * 0.5, 0.0, -(max_z - min_z) * scale_xz * 0.5],
            "max": [(max_x - min_x) * scale_xz * 0.5, (max_y - min_y) * scale_y, (max_z - min_z) * scale_xz * 0.5],
        },
    }
    collision = build_height_grid(items, center_x, min_y, center_z, scale_xz, scale_y)
    metrics.update(collision[1])
    return transformed, metrics, collision[0]


def barycentric_height(x, z, a, b, c):
    denominator = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2])
    if abs(denominator) < 1e-9:
        return None
    u = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / denominator
    v = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / denominator
    w = 1.0 - u - v
    if u < -1e-5 or v < -1e-5 or w < -1e-5:
        return None
    return u * a[1] + v * b[1] + w * c[1]


def build_height_grid(items, center_x, min_y, center_z, scale_xz, scale_y):
    min_x = min(position[0] for item in items for position in item["pos"])
    max_x = max(position[0] for item in items for position in item["pos"])
    min_z = min(position[2] for item in items for position in item["pos"])
    max_z = max(position[2] for item in items for position in item["pos"])
    origin_x = (min_x - center_x) * scale_xz
    origin_z = (min_z - center_z) * scale_xz
    cell_x = (max_x - min_x) * scale_xz / (GRID - 1)
    cell_z = (max_z - min_z) * scale_xz / (GRID - 1)
    heights = [-999.0] * (GRID * GRID)
    accepted = 0
    for item in items:
        vertices = item["pos"]
        for face in item["faces"]:
            a0, b0, c0 = (vertices[index] for index in face)
            a = ((a0[0] - center_x) * scale_xz, (a0[1] - min_y) * scale_y, (a0[2] - center_z) * scale_xz)
            b = ((b0[0] - center_x) * scale_xz, (b0[1] - min_y) * scale_y, (b0[2] - center_z) * scale_xz)
            c = ((c0[0] - center_x) * scale_xz, (c0[1] - min_y) * scale_y, (c0[2] - center_z) * scale_xz)
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            length = math.sqrt(nx * nx + ny * ny + nz * nz)
            if length < 1e-8 or ny / length < 0.52:
                continue
            accepted += 1
            gx0 = max(0, int(math.floor((min(a[0], b[0], c[0]) - origin_x) / cell_x)))
            gx1 = min(GRID - 1, int(math.ceil((max(a[0], b[0], c[0]) - origin_x) / cell_x)))
            gz0 = max(0, int(math.floor((min(a[2], b[2], c[2]) - origin_z) / cell_z)))
            gz1 = min(GRID - 1, int(math.ceil((max(a[2], b[2], c[2]) - origin_z) / cell_z)))
            if gx1 - gx0 > 32 or gz1 - gz0 > 32:
                continue
            for gz in range(gz0, gz1 + 1):
                sample_z = origin_z + gz * cell_z
                for gx in range(gx0, gx1 + 1):
                    sample_x = origin_x + gx * cell_x
                    height = barycentric_height(sample_x, sample_z, a, b, c)
                    if height is None:
                        continue
                    offset = gz * GRID + gx
                    if height > heights[offset]:
                        heights[offset] = height
    valid = sum(1 for height in heights if height > -900.0)
    if valid < GRID * GRID // 20:
        raise AssetError(f"track collision height grid is too sparse ({valid}/{GRID * GRID} cells)")
    info = {
        "collision_grid_width": GRID,
        "collision_grid_height": GRID,
        "collision_valid_cells": valid,
        "collision_upward_triangles": accepted,
        "collision_origin_x": origin_x,
        "collision_origin_z": origin_z,
        "collision_cell_x": cell_x,
        "collision_cell_z": cell_z,
    }
    return {"heights": heights, **info}, info


def write_kmesh(parts, output):
    if not parts or len(parts) > 16:
        raise AssetError(f"KMSH supports 1..16 parts, got {len(parts)}")
    table = HEADER.size
    blob = bytearray(HEADER.size + len(parts) * PART.size)
    HEADER.pack_into(blob, 0, b"KMSH", 1, len(parts), table)
    cursor = len(blob)
    for part_index, part in enumerate(parts):
        vertices = part["vertices"]
        indices = part["indices"]
        if not vertices or not indices or len(vertices) > 65535:
            raise AssetError(f"{part['name']} has invalid geometry counts")
        if len(indices) % 3:
            raise AssetError(f"{part['name']} index count is not a triangle list")
        if max(indices) >= len(vertices) or max(indices) > 65535:
            raise AssetError(f"{part['name']} contains an out-of-range 16-bit index")
        while cursor % 4:
            blob.append(0)
            cursor += 1
        vertex_bytes = b"".join(VERTEX.pack(*vertex) for vertex in vertices)
        vertex_offset = cursor
        blob.extend(vertex_bytes)
        cursor += len(vertex_bytes)
        while cursor % 4:
            blob.append(0)
            cursor += 1
        index_bytes = struct.pack("<" + "H" * len(indices), *indices)
        index_offset = cursor
        blob.extend(index_bytes)
        cursor += len(index_bytes)
        PART.pack_into(
            blob, table + part_index * PART.size,
            part["name"].encode("ascii", "replace")[:15].ljust(16, b"\0"),
            part["material"], len(vertices), len(indices),
            vertex_offset, index_offset, len(vertex_bytes), len(index_bytes),
            0, *part["pivot"])
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(blob)
    return len(blob)


def write_header(mesh_path, header_path, symbol):
    raw = mesh_path.read_bytes()
    guard = symbol.upper() + "_ASSET_H"
    lines = [f"#ifndef {guard}", f"#define {guard}", "#include <stddef.h>",
             "#include <stdint.h>", f"static const uint8_t {symbol}_kmesh[] = {{"]
    for offset in range(0, len(raw), 16):
        lines.append("    " + ", ".join(f"0x{value:02X}" for value in raw[offset:offset + 16]) + ",")
    lines += ["};", f"static const size_t {symbol}_kmesh_size = sizeof({symbol}_kmesh);", "#endif", ""]
    header_path.parent.mkdir(parents=True, exist_ok=True)
    header_path.write_text("\n".join(lines), encoding="utf-8")


def write_collision_header(collision, header_path):
    heights = collision["heights"]
    lines = [
        "#ifndef MONZA_MAP_COLLISION_H",
        "#define MONZA_MAP_COLLISION_H",
        "#define MONZA_MAP_GRID_W 128u",
        "#define MONZA_MAP_GRID_H 128u",
        f"#define MONZA_MAP_ORIGIN_X ({collision['collision_origin_x']:.8f}f)",
        f"#define MONZA_MAP_ORIGIN_Z ({collision['collision_origin_z']:.8f}f)",
        f"#define MONZA_MAP_CELL_X ({collision['collision_cell_x']:.8f}f)",
        f"#define MONZA_MAP_CELL_Z ({collision['collision_cell_z']:.8f}f)",
        "static const float monza_map_height_samples[MONZA_MAP_GRID_W * MONZA_MAP_GRID_H] = {",
    ]
    for offset in range(0, len(heights), 8):
        lines.append("    " + ", ".join(f"{value:.5f}f" for value in heights[offset:offset + 8]) + ",")
    lines += ["};", "#endif", ""]
    header_path.parent.mkdir(parents=True, exist_ok=True)
    header_path.write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vehicle", type=Path, required=True)
    parser.add_argument("--track", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--vehicle-scale", type=float, default=0.55)
    parser.add_argument("--track-scale", type=float, default=8.0)
    parser.add_argument("--track-vertical-scale", type=float, default=4.5)
    args = parser.parse_args()
    try:
        out = args.output_dir
        vehicle_doc, vehicle_bin = read_glb(args.vehicle)
        vehicle_items, wheel_centers = collect_skinned_vehicle(vehicle_doc, vehicle_bin)
        vehicle_parts, vehicle_metrics = make_vehicle_parts(
            vehicle_items, args.vehicle_scale, wheel_centers)
        vehicle_mesh = out / "buggy.kmesh"
        vehicle_header = out / "generated" / "buggy_asset.h"
        vehicle_report_path = out / "buggy_report.json"
        vehicle_bytes = write_kmesh(vehicle_parts, vehicle_mesh)
        write_header(vehicle_mesh, vehicle_header, "monza_buggy")
        vehicle_report = {
            "source": args.vehicle.name, "source_bytes": args.vehicle.stat().st_size,
            "format": "KMSH", "version": 1, "skin_baked": True,
            "part_count": len(vehicle_parts),
            "parts": [{"name": part["name"], "material": part["matname"],
                       "vertices": len(part["vertices"]), "indices": len(part["indices"]),
                       "triangles": len(part["indices"]) // 3} for part in vehicle_parts],
            "mesh_bytes": vehicle_bytes, **vehicle_metrics,
        }
        vehicle_report_path.parent.mkdir(parents=True, exist_ok=True)
        vehicle_report_path.write_text(json.dumps(vehicle_report, indent=2) + "\n", encoding="utf-8")

        track_doc, track_bin = read_glb(args.track)
        track_items = collect(track_doc, track_bin)
        track_parts, track_metrics, collision = make_track_parts(
            track_items, args.track_scale, args.track_vertical_scale)
        track_mesh = out / "ahvenisto.kmesh"
        track_header = out / "generated" / "ahvenisto_asset.h"
        track_report_path = out / "ahvenisto_report.json"
        collision_header = out / "generated" / "map_collision.h"
        track_bytes = write_kmesh(track_parts, track_mesh)
        write_header(track_mesh, track_header, "monza_ahvenisto")
        write_collision_header(collision, collision_header)
        track_report = {
            "source": args.track.name, "source_bytes": args.track.stat().st_size,
            "format": "KMSH", "version": 1, "part_count": len(track_parts),
            "parts": [{"name": part["name"], "material": part["matname"],
                       "vertices": len(part["vertices"]), "indices": len(part["indices"]),
                       "triangles": len(part["indices"]) // 3} for part in track_parts],
            "triangles": sum(len(part["indices"]) // 3 for part in track_parts),
            "mesh_bytes": track_bytes, **track_metrics,
        }
        track_report_path.parent.mkdir(parents=True, exist_ok=True)
        track_report_path.write_text(json.dumps(track_report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({"vehicle": vehicle_report, "track": track_report}, indent=2))
        return 0
    except (OSError, ValueError, KeyError, IndexError, struct.error) as exc:
        print(f"Game asset conversion failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
