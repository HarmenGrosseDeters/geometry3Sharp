#!/usr/bin/env python3
"""Convert .raw contact sheets under --data-dir/renders_<tag> into labeled PNGs."""
import argparse
import glob
import os
import struct
from PIL import Image, ImageDraw


def convert_one(raw_path):
    with open(raw_path, "rb") as f:
        n_rows, n_cols, res = struct.unpack("<iii", f.read(12))
        label_w = 90
        img = Image.new("RGB", (label_w + n_cols * res, n_rows * res), (24, 24, 24))
        draw = ImageDraw.Draw(img)
        for r in range(n_rows):
            (llen,) = struct.unpack("<i", f.read(4))
            label = f.read(llen).decode("ascii")
            draw.text((6, r * res + res // 2 - 6), label, fill=(240, 240, 240))
            for c in range(n_cols):
                rgba = f.read(res * res * 4)
                tile = Image.frombytes("RGBA", (res, res), rgba).convert("RGB")
                img.paste(tile, (label_w + c * res, r * res))
    png_path = raw_path[:-4] + ".png"
    img.save(png_path)
    print(f"Saved {os.path.basename(png_path)} ({img.size[0]}x{img.size[1]})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--render-dir", required=True)
    args = ap.parse_args()
    for p in sorted(glob.glob(os.path.join(args.render_dir, "*.raw"))):
        convert_one(p)


if __name__ == "__main__":
    main()
