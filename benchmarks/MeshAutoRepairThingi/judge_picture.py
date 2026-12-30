#!/usr/bin/env python3
"""The picture that goes with an answer of judge_bounds.py (#3248): three cuts through the place that the answer names, the whole model and a close-up. For a reader of undecided cases.

  judge_picture.py in.g3ar out.g3ar picture.png      needs matplotlib. Grey: the file. Red: the result. Circle: the place.
"""
import struct
import sys

import matplotlib
import numpy as np

import judge_bounds as jb

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

REASON = {"wrong": ("lost", "lid", "unopened", "under"), "undecided": ("buried", "small", "added"), "inside": ("filled", "emptied", "walls"), "right": ("lost", "added", "buried")}


def read(path):
    with open(path, "rb") as f:
        b = f.read()
    v, t = struct.unpack_from("<ii", b, 8)
    return np.frombuffer(b, "<f8", 3 * v, 16).reshape(-1, 3), np.frombuffer(b, "<i4", 3 * t, 16 + 24 * v).reshape(-1, 3)


def cut(mesh, axis, at):
    """the lines in which the triangles cross the plane, as (line, end, coordinate)"""
    V, T = mesh
    d = V[:, axis] - at
    T = T[(d[T].min(1) < 0) & (d[T].max(1) >= 0)]
    ends = []
    for i in range(3):
        a, b = T[:, i], T[:, (i + 1) % 3]
        way = np.where(d[a] == d[b], 1, d[a] - d[b])
        u = np.where((d[a] < 0) != (d[b] < 0), d[a] / way, np.nan)[:, None]
        ends.append(V[a] + u * (V[b] - V[a]))
    ends = np.stack(ends, 1)
    return ends[~np.isnan(ends[:, :, 0])].reshape(-1, 2, 3)[:, :, [k for k in range(3) if k != axis]]


def place_of(answer, numbers):
    """the name and the point of the largest place behind the answer, or none"""
    names = [n for n in REASON[answer] if n in numbers["where"]] or list(numbers["where"])
    return max(((n, numbers["where"][n]) for n in names), key=lambda x: numbers[x[0]], default=(None, None))


def draw(a, b, png):
    numbers, faults = jb.measure(a, b, sound=True)
    answer, why = jb.verdict(numbers, faults)
    name, p = place_of(answer, numbers) if "where" in numbers else (None, None)
    file, result = read(a), read(b)
    used = file[0][np.unique(file[1])]
    lo, hi = used.min(0), used.max(0)
    size = np.linalg.norm(hi - lo)
    p = np.array(p) if p is not None else (lo + hi) / 2 + 1.37e-3 * size
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    for axis in range(3):
        k = [x for x in range(3) if x != axis]
        lines = [(cut(m, axis, p[axis] + 1e-7 * size), c, w) for m, c, w in ((file, "#9aa0a6", 4), (result, "#d1242f", 1.2))]
        for row, (middle, half) in enumerate((((lo + hi) / 2, 0.52 * size), (p, 0.06 * size))):
            x = axes[row, axis]
            for s, c, w in lines:
                x.add_collection(LineCollection(s, colors=c, linewidths=w))
            x.set_xlim(middle[k[0]] - half, middle[k[0]] + half)
            x.set_ylim(middle[k[1]] - half, middle[k[1]] + half)
            x.set_aspect("equal")
            x.set_xticks([])
            x.set_yticks([])
            x.set_title(("cut across " if row == 0 else "close-up, across ") + "xyz"[axis])
            if row == 0:
                x.plot(p[k[0]], p[k[1]], "o", ms=24, mfc="none", mec="k")
    fig.suptitle(f"{answer}: {', '.join(why) or 'nothing found'}" + (f" ({name}, {100 * numbers[name]:.1f} % of its object)" if name else "") + "   grey: file, red: result")
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)
    return answer, name


if __name__ == "__main__":
    print(*draw(*sys.argv[1:4]))
