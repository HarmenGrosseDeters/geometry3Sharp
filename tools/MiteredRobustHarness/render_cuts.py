#!/usr/bin/env python3
"""Pure-Python PNG renderer (stdlib zlib + struct only) for MeshMiteredOffset cross-section cut pictures."""
import json
import math
import os
import struct
import sys
import zlib

# Minimal 5x7 bitmap font (uppercase + digits + punctuation)
FONT = {
    "A": ["01110","10001","10001","11111","10001","10001","10001"],
    "B": ["11110","10001","10001","11110","10001","10001","11110"],
    "C": ["01110","10001","10000","10000","10000","10001","01110"],
    "D": ["11100","10010","10001","10001","10001","10010","11100"],
    "E": ["11111","10000","10000","11110","10000","10000","11111"],
    "F": ["11111","10000","10000","11110","10000","10000","10000"],
    "G": ["01110","10001","10000","10111","10001","10001","01110"],
    "H": ["10001","10001","10001","11111","10001","10001","10001"],
    "I": ["01110","00100","00100","00100","00100","00100","01110"],
    "J": ["00111","00010","00010","00010","10010","10010","01100"],
    "K": ["10001","10010","10100","11000","10100","10010","10001"],
    "L": ["10000","10000","10000","10000","10000","10000","11111"],
    "M": ["10001","11011","10101","10101","10001","10001","10001"],
    "N": ["10001","11001","10101","10011","10001","10001","10001"],
    "O": ["01110","10001","10001","10001","10001","10001","01110"],
    "P": ["11110","10001","10001","11110","10000","10000","10000"],
    "Q": ["01110","10001","10001","10001","10101","10010","01101"],
    "R": ["11110","10001","10001","11110","10100","10010","10001"],
    "S": ["01111","10000","10000","01110","00001","00001","11110"],
    "T": ["11111","00100","00100","00100","00100","00100","00100"],
    "U": ["10001","10001","10001","10001","10001","10001","01110"],
    "V": ["10001","10001","10001","10001","10001","01010","00100"],
    "W": ["10001","10001","10001","10101","10101","11011","10001"],
    "X": ["10001","10001","01010","00100","01010","10001","10001"],
    "Y": ["10001","10001","01010","00100","00100","00100","00100"],
    "Z": ["11111","00001","00010","00100","01000","10000","11111"],
    "0": ["01110","10011","10101","10101","11001","10001","01110"],
    "1": ["00100","01100","00100","00100","00100","00100","01110"],
    "2": ["01110","10001","00001","00110","01000","10000","11111"],
    "3": ["11110","00001","00001","01110","00001","00001","11110"],
    "4": ["00010","00110","01010","10010","11111","00010","00010"],
    "5": ["11111","10000","11110","00001","00001","10001","01110"],
    "6": ["01110","10000","11110","10001","10001","10001","01110"],
    "7": ["11111","00001","00010","00100","01000","01000","01000"],
    "8": ["01110","10001","10001","01110","10001","10001","01110"],
    "9": ["01110","10001","10001","01111","00001","00001","01110"],
    ":": ["00000","00100","00100","00000","00100","00100","00000"],
    ".": ["00000","00000","00000","00000","00000","01100","01100"],
    ",": ["00000","00000","00000","00000","00100","00100","01000"],
    "-": ["00000","00000","00000","11111","00000","00000","00000"],
    "+": ["00000","00100","00100","11111","00100","00100","00000"],
    "=": ["00000","00000","11111","00000","11111","00000","00000"],
    "/": ["00001","00010","00010","00100","01000","01000","10000"],
    "(": ["00010","00100","01000","01000","01000","00100","00010"],
    ")": ["01000","00100","00010","00010","00010","00100","01000"],
    "_": ["00000","00000","00000","00000","00000","00000","11111"],
    " ": ["00000","00000","00000","00000","00000","00000","00000"],
}


class Canvas:
    def __init__(self, w, h, bg=(255, 255, 255)):
        self.w = w
        self.h = h
        self.buf = bytearray(bg) * (w * h)

    def px(self, x, y, col):
        if 0 <= x < self.w and 0 <= y < self.h:
            i = (y * self.w + x) * 3
            self.buf[i] = col[0]
            self.buf[i + 1] = col[1]
            self.buf[i + 2] = col[2]

    def rect(self, x0, y0, x1, y1, col):
        for x in range(max(0, x0), min(self.w, x1 + 1)):
            self.px(x, y0, col)
            self.px(x, y1, col)
        for y in range(max(0, y0), min(self.h, y1 + 1)):
            self.px(x0, y, col)
            self.px(x1, y, col)

    def fill_rect(self, x0, y0, x1, y1, col):
        x0, x1 = max(0, x0), min(self.w - 1, x1)
        y0, y1 = max(0, y0), min(self.h - 1, y1)
        row = bytes(col) * (x1 - x0 + 1)
        for y in range(y0, y1 + 1):
            start = (y * self.w + x0) * 3
            self.buf[start:start + len(row)] = row

    def line(self, x0, y0, x1, y1, col, thick=1):
        dx = x1 - x0
        dy = y1 - y0
        steps = max(int(max(abs(dx), abs(dy))), 1)
        r = thick // 2
        for i in range(steps + 1):
            t = i / steps
            x = int(round(x0 + dx * t))
            y = int(round(y0 + dy * t))
            if r == 0:
                self.px(x, y, col)
            else:
                for ox in range(-r, r + 1):
                    for oy in range(-r, r + 1):
                        self.px(x + ox, y + oy, col)

    def text(self, x, y, s, col=(20, 20, 20), scale=2):
        cx = x
        for ch in s.upper():
            glyph = FONT.get(ch, FONT[" "])
            for gy, row in enumerate(glyph):
                for gx, bit in enumerate(row):
                    if bit == "1":
                        for sy in range(scale):
                            for sx in range(scale):
                                self.px(cx + gx * scale + sx, y + gy * scale + sy, col)
            cx += 6 * scale

    def save_png(self, path):
        raw = bytearray()
        stride = self.w * 3
        for y in range(self.h):
            raw.append(0)
            raw.extend(self.buf[y * stride:(y + 1) * stride])
        def chunk(tag, data):
            crc = zlib.crc32(tag + data) & 0xFFFFFFFF
            return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)
        ihdr = struct.pack(">IIBBBBB", self.w, self.h, 8, 2, 0, 0, 0)
        idat = zlib.compress(bytes(raw), 6)
        with open(path, "wb") as f:
            f.write(b"\x89PNG\r\n\x1a\n")
            f.write(chunk(b"IHDR", ihdr))
            f.write(chunk(b"IDAT", idat))
            f.write(chunk(b"IEND", b""))


def render(slice_json_path, out_png_path):
    with open(slice_json_path, encoding="utf-8") as f:
        data = json.load(f)

    W, H = 1200, 920
    c = Canvas(W, H, (248, 250, 252))

    # Header bar
    c.fill_rect(0, 0, W - 1, 56, (15, 23, 42))
    mode = data["mode"]
    verdict = data["verdict"]
    off_col = (2, 132, 199) if mode == "Outward" else ((220, 38, 38) if mode == "Inward" else (124, 58, 237))
    if verdict == "silent-wrong":
        off_col = (234, 88, 12)
    title = f"ID {data['id']}  {mode}  VERDICT:{verdict}  COMPS:{data.get('res_comps',0)}"
    sub = f"D={data['d']:.4g}  MIN={data.get('min_surf_d',-1):.3f}D  MAX={data.get('max_surf_d',-1):.3f}D"
    c.text(16, 10, title[:75], (248, 250, 252), scale=2)
    c.text(16, 32, sub[:80], (148, 163, 184), scale=2)

    # Legend pills
    c.fill_rect(W - 290, 14, W - 266, 26, (31, 41, 55))
    c.text(W - 258, 14, "INPUT", (226, 232, 240), scale=2)
    c.fill_rect(W - 170, 14, W - 146, 26, off_col)
    c.text(W - 138, 14, "OFFSET", (226, 232, 240), scale=2)

    panels = [
        (20, 72, 588, 476),
        (612, 72, 1180, 476),
        (20, 496, 588, 900),
        (612, 496, 1180, 900),
    ]
    d = max(1e-30, data["d"])

    for idx, sl in enumerate(data["slices"][:4]):
        px0, py0, px1, py1 = panels[idx]
        c.fill_rect(px0, py0, px1, py1, (255, 255, 255))
        c.rect(px0, py0, px1, py1, (203, 213, 225))
        c.text(px0 + 10, py0 + 8, sl["name"], (30, 41, 59), scale=2)

        in_segs = sl["in_segs"]
        res_segs = sl["res_segs"]
        if sl.get("zoom"):
            zu, zv = sl["zu"], sl["zv"]
            half = max(6.0 * d, 0.08 * math.hypot(
                data["bounds"][3] - data["bounds"][0],
                data["bounds"][4] - data["bounds"][1],
            ))
            u0, u1 = zu - half, zu + half
            v0, v1 = zv - half, zv + half
        else:
            all_pts_u, all_pts_v = [], []
            for seg in in_segs + res_segs:
                all_pts_u.extend((seg[0], seg[2]))
                all_pts_v.extend((seg[1], seg[3]))
            if all_pts_u:
                u0, u1 = min(all_pts_u), max(all_pts_u)
                v0, v1 = min(all_pts_v), max(all_pts_v)
            else:
                u0, u1, v0, v1 = -1.0, 1.0, -1.0, 1.0

        pad_px = 34
        pw = (px1 - px0) - 2 * pad_px
        ph = (py1 - py0) - 2 * pad_px - 16
        du = max(1e-12, u1 - u0)
        dv = max(1e-12, v1 - v0)
        scale = min(pw / du, ph / dv) * 0.92
        cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        cx_px = 0.5 * (px0 + px1)
        cy_px = py0 + 28 + 0.5 * ((py1 - py0) - 28)

        def to_px(u, v):
            return (cx_px + (u - cu) * scale, cy_px - (v - cv) * scale)

        def clip_seg(seg):
            x0, y0 = to_px(seg[0], seg[1])
            x1, y1 = to_px(seg[2], seg[3])
            if (x0 < px0 + 2 and x1 < px0 + 2) or (x0 > px1 - 2 and x1 > px1 - 2):
                return None
            if (y0 < py0 + 24 and y1 < py0 + 24) or (y0 > py1 - 2 and y1 > py1 - 2):
                return None
            # Clamp roughly to panel interior
            x0 = max(px0 + 3, min(px1 - 3, x0))
            x1 = max(px0 + 3, min(px1 - 3, x1))
            y0 = max(py0 + 26, min(py1 - 3, y0))
            y1 = max(py0 + 26, min(py1 - 3, y1))
            return x0, y0, x1, y1

        for seg in res_segs:
            cs = clip_seg(seg)
            if cs:
                c.line(cs[0], cs[1], cs[2], cs[3], off_col, thick=2)
        for seg in in_segs:
            cs = clip_seg(seg)
            if cs:
                c.line(cs[0], cs[1], cs[2], cs[3], (31, 41, 55), thick=2)

        # Draw d and 2d scale bar at bottom-left of each panel
        bar_len = int(round(d * scale))
        if 4 <= bar_len <= 180:
            bx, by = px0 + 16, py1 - 16
            c.line(bx, by, bx + bar_len, by, (15, 23, 42), thick=2)
            c.line(bx, by - 4, bx, by + 4, (15, 23, 42), thick=1)
            c.line(bx + bar_len, by - 4, bx + bar_len, by + 4, (15, 23, 42), thick=1)
            c.text(bx + bar_len + 8, by - 6, "1D", (71, 85, 105), scale=1)
            if 2 * bar_len <= 200:
                c.line(bx + bar_len, by, bx + 2 * bar_len, by, (100, 116, 139), thick=1)
                c.line(bx + 2 * bar_len, by - 4, bx + 2 * bar_len, by + 4, (100, 116, 139), thick=1)
                c.text(bx + 2 * bar_len + 6, by - 6, "2D", (100, 116, 139), scale=1)

    os.makedirs(os.path.dirname(os.path.abspath(out_png_path)), exist_ok=True)
    c.save_png(out_png_path)
    print(f"Rendered {out_png_path}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: render_cuts.py <slice.json> <out.png>")
    render(sys.argv[1], sys.argv[2])
