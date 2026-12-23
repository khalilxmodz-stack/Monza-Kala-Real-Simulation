#!/usr/bin/env python3
"""Convert the uploaded sky image into a 16:9 RGBA C header."""
import argparse
from pathlib import Path
from PIL import Image, ImageOps

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--width", type=int, default=512)
    parser.add_argument("--height", type=int, default=288)
    args = parser.parse_args()
    image = Image.open(args.source).convert("RGB")
    image = ImageOps.fit(image, (args.width, args.height),
        method=Image.Resampling.LANCZOS, centering=(0.5, 0.42))
    raw = image.convert("RGBA").tobytes()
    lines = ["#ifndef MONZA_SKYBOX_ASSET_H", "#define MONZA_SKYBOX_ASSET_H",
        "#include <stdint.h>", f"#define MONZA_SKYBOX_WIDTH {args.width}u",
        f"#define MONZA_SKYBOX_HEIGHT {args.height}u",
        "static const uint8_t monza_skybox_rgba[] = {"]
    for offset in range(0, len(raw), 16):
        lines.append("    " + ", ".join(f"0x{x:02X}" for x in raw[offset:offset+16]) + ",")
    lines += ["};", "#endif", ""]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(f"Sky: {args.source} -> {args.width}x{args.height} RGBA ({len(raw)} bytes)")

if __name__ == "__main__":
    main()
