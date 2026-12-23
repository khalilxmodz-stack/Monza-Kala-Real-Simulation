#!/usr/bin/env python3
"""Bake embedded glTF base-colour images into small RGBA C headers."""
from __future__ import annotations
import argparse, json, struct
from io import BytesIO
from pathlib import Path
from PIL import Image

def read_glb(path: Path):
    raw = path.read_bytes()
    if len(raw) < 20:
        raise ValueError("GLB is too small")
    magic, version, total = struct.unpack_from("<4sII", raw)
    if magic != b"glTF" or version != 2 or total != len(raw):
        raise ValueError("expected a complete glTF 2.0 GLB")
    offset, document, binary = 12, None, b""
    while offset < len(raw):
        length, kind = struct.unpack_from("<II", raw, offset)
        offset += 8
        chunk = raw[offset:offset + length]
        if len(chunk) != length:
            raise ValueError("truncated GLB chunk")
        if kind == 0x4E4F534A:
            document = json.loads(chunk.rstrip(b" \t\r\n\0").decode("utf-8"))
        elif kind == 0x004E4942:
            binary = chunk
        offset += length
    if document is None:
        raise ValueError("GLB JSON chunk is missing")
    return document, binary

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("glb", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--symbol", choices=("car", "map"), required=True)
    parser.add_argument("--max-dimension", type=int, default=256)
    args = parser.parse_args()
    doc, binary = read_glb(args.glb)
    images = doc.get("images", [])
    if not images:
        raise ValueError(f"{args.glb} does not embed any images")
    prefix, macro = f"monza_{args.symbol}", f"MONZA_{args.symbol.upper()}"
    rows = []
    for index, image in enumerate(images):
        if "bufferView" not in image:
            raise ValueError(f"image {index} is not embedded in the GLB")
        view = doc["bufferViews"][image["bufferView"]]
        start, end = view.get("byteOffset", 0), view.get("byteOffset", 0) + view["byteLength"]
        if start < 0 or end > len(binary):
            raise ValueError(f"image {index} lies outside the GLB BIN chunk")
        bitmap = Image.open(BytesIO(binary[start:end])).convert("RGBA")
        bitmap.thumbnail((args.max_dimension, args.max_dimension), Image.Resampling.LANCZOS)
        rows.append((bitmap.width, bitmap.height, bitmap.tobytes()))
    texture_images = doc.get("textures", [])
    material_images = []
    for material in doc.get("materials", []):
        info = material.get("pbrMetallicRoughness", {}).get("baseColorTexture", {})
        texture_index = info.get("index")
        source_index = (texture_images[texture_index].get("source")
                        if texture_index is not None and texture_index < len(texture_images) else None)
        material_images.append(source_index if source_index is not None and source_index < len(rows) else 255)
    lines = [
        f"#ifndef {macro}_TEXTURES_ASSET_H", f"#define {macro}_TEXTURES_ASSET_H",
        "#include <stdint.h>", f"#define {macro}_TEXTURE_IMAGE_COUNT {len(rows)}u",
        f"#define {macro}_MATERIAL_COUNT {len(material_images)}u",
    ]
    for i, (width, height, rgba) in enumerate(rows):
        lines += [f"static const uint8_t {prefix}_texture_{i}_rgba[] = {{"]
        for offset in range(0, len(rgba), 16):
            lines.append("    " + ", ".join(f"0x{x:02X}" for x in rgba[offset:offset+16]) + ",")
        lines += ["};"]
    lines += [
        f"static const uint32_t {prefix}_texture_width[{macro}_TEXTURE_IMAGE_COUNT] = {{",
        "    " + ", ".join(f"{w}u" for w, _, _ in rows) + ",", "};",
        f"static const uint32_t {prefix}_texture_height[{macro}_TEXTURE_IMAGE_COUNT] = {{",
        "    " + ", ".join(f"{h}u" for _, h, _ in rows) + ",", "};",
        f"static const uint8_t *const {prefix}_texture_pixels[{macro}_TEXTURE_IMAGE_COUNT] = {{",
        "    " + ", ".join(f"{prefix}_texture_{i}_rgba" for i in range(len(rows))) + ",", "};",
        f"static const uint8_t {prefix}_material_image[{macro}_MATERIAL_COUNT] = {{",
        "    " + ", ".join(f"{x}u" for x in material_images) + ",", "};", "#endif", "",
    ]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps({"source": str(args.glb), "images": [
        {"width": w, "height": h, "rgba_bytes": len(data)} for w, h, data in rows
    ], "materials_to_images": material_images,
    "total_rgba_bytes": sum(len(data) for _, _, data in rows)}, indent=2))

if __name__ == "__main__":
    main()
