#!/usr/bin/env python3
"""Validate a glTF 2.0 binary and print a compact asset report (stdlib only)."""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any

GLB_MAGIC = b"glTF"
JSON_CHUNK = 0x4E4F534A
BIN_CHUNK = 0x004E4942
COMPONENT_BYTES = {5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4}
TYPE_COMPONENTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT2": 4, "MAT3": 9, "MAT4": 16}


class GlbError(ValueError):
    pass


def parse_glb(path: Path) -> dict[str, Any]:
    data = path.read_bytes()
    if len(data) < 20:
        raise GlbError("file is too short to be a GLB container")

    magic, version, declared_length = struct.unpack_from("<4sII", data, 0)
    if magic != GLB_MAGIC:
        raise GlbError("invalid GLB magic; expected 'glTF'")
    if version != 2:
        raise GlbError(f"only glTF 2.0 binary is supported, found version {version}")
    if declared_length != len(data):
        raise GlbError(f"GLB header length {declared_length} does not match file size {len(data)}")

    offset = 12
    document = None
    binary_chunk = None
    chunks: list[int] = []
    while offset < len(data):
        if offset + 8 > len(data):
            raise GlbError("truncated chunk header")
        chunk_length, chunk_type = struct.unpack_from("<II", data, offset)
        offset += 8
        end = offset + chunk_length
        if end > len(data):
            raise GlbError("chunk extends beyond end of file")
        chunks.append(chunk_type)
        chunk = data[offset:end]
        if chunk_type == JSON_CHUNK:
            if document is not None:
                raise GlbError("multiple JSON chunks are not valid in this pipeline")
            document = json.loads(chunk.rstrip(b" \t\r\n\x00").decode("utf-8"))
        elif chunk_type == BIN_CHUNK:
            if binary_chunk is not None:
                raise GlbError("multiple BIN chunks are not valid in a GLB 2.0 file")
            binary_chunk = chunk
        offset = end

    if document is None:
        raise GlbError("missing JSON chunk")
    asset = document.get("asset", {})
    if asset.get("version") != "2.0":
        raise GlbError("JSON asset.version is not 2.0")

    buffers = document.get("buffers", [])
    if buffers and binary_chunk is not None:
        declared_bin_length = buffers[0].get("byteLength", 0)
        if declared_bin_length > len(binary_chunk):
            raise GlbError("buffer[0] is larger than the GLB BIN chunk")

    accessors = document.get("accessors", [])
    views = document.get("bufferViews", [])
    for index, accessor in enumerate(accessors):
        component_type = accessor.get("componentType")
        accessor_type = accessor.get("type")
        if component_type not in COMPONENT_BYTES or accessor_type not in TYPE_COMPONENTS:
            raise GlbError(f"accessor {index} has an unsupported component or element type")
        if accessor.get("count", 0) < 0:
            raise GlbError(f"accessor {index} has a negative element count")
        view_id = accessor.get("bufferView")
        if view_id is not None and (view_id < 0 or view_id >= len(views)):
            raise GlbError(f"accessor {index} references a missing bufferView")

    mesh_reports = []
    vertex_total = 0
    index_total = 0
    triangle_total = 0
    primitive_total = 0
    position_accessor_ids: set[int] = set()
    for mesh_index, mesh in enumerate(document.get("meshes", [])):
        primitive_reports = []
        for primitive_index, primitive in enumerate(mesh.get("primitives", [])):
            attributes = primitive.get("attributes", {})
            position_id = attributes.get("POSITION")
            if position_id is None or position_id < 0 or position_id >= len(accessors):
                raise GlbError(f"mesh {mesh_index} primitive {primitive_index} has no valid POSITION accessor")
            indices_id = primitive.get("indices")
            if indices_id is not None and (indices_id < 0 or indices_id >= len(accessors)):
                raise GlbError(f"mesh {mesh_index} primitive {primitive_index} references a missing index accessor")
            position_accessor_ids.add(position_id)
            vertex_count = accessors[position_id].get("count", 0)
            index_count = accessors[indices_id].get("count", 0) if indices_id is not None else vertex_count
            mode = primitive.get("mode", 4)
            triangles = index_count // 3 if mode == 4 else max(0, index_count - 2) if mode in (5, 6) else 0
            vertex_total += vertex_count
            index_total += index_count
            triangle_total += triangles
            primitive_total += 1
            primitive_reports.append({
                "vertices": vertex_count,
                "indices": index_count,
                "triangles_estimate": triangles,
                "mode": mode,
                "material": primitive.get("material"),
                "attributes": sorted(attributes.keys()),
            })
        mesh_reports.append({
            "name": mesh.get("name", f"mesh_{mesh_index}"),
            "primitives": primitive_reports,
        })

    nodes = document.get("nodes", [])
    wheel_pattern = ("wheel", "tyre", "tire", "rim")
    wheel_candidates = [
        node.get("name", f"node_{i}")
        for i, node in enumerate(nodes)
        if any(token in node.get("name", "").lower() for token in wheel_pattern)
    ]
    image_reports = []
    for image_index, image in enumerate(document.get("images", [])):
        image_reports.append({
            "name": image.get("name", f"image_{image_index}"),
            "mimeType": image.get("mimeType"),
            "embedded": "bufferView" in image,
            "uri": image.get("uri"),
        })

    return {
        "file": path.name,
        "file_bytes": len(data),
        "container": "GLB",
        "glb_version": version,
        "generator": asset.get("generator"),
        "scene_count": len(document.get("scenes", [])),
        "node_count": len(nodes),
        "mesh_count": len(document.get("meshes", [])),
        "primitive_count": primitive_total,
        "vertex_count": vertex_total,
        "index_count": index_total,
        "triangle_count_estimate": triangle_total,
        "position_accessor_count": len(position_accessor_ids),
        "material_count": len(document.get("materials", [])),
        "texture_count": len(document.get("textures", [])),
        "images": image_reports,
        "wheel_node_candidates": wheel_candidates,
        "meshes": mesh_reports,
        "warnings": [] if len(wheel_candidates) >= 4 else [
            "Fewer than four wheel-named nodes were detected; confirm wheel separation before rigging."
        ],
        "chunks": [f"0x{chunk:08X}" for chunk in chunks],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("glb", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    try:
        report = parse_glb(args.glb)
    except (OSError, UnicodeError, json.JSONDecodeError, struct.error, GlbError) as exc:
        print(f"GLB validation failed: {exc}", file=sys.stderr)
        return 1

    rendered = json.dumps(report, indent=2, ensure_ascii=False)
    print(rendered)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
