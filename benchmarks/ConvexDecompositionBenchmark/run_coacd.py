#!/usr/bin/env python3
"""
Black-box wrapper for CoACD (MIT, pip package coacd==1.0.14) used by
ConvexDecompositionBenchmark (issue #3084).

Usage:
    run_coacd.py <in.obj> <out.obj> <threshold> <seed> <threads> [real_metric:0|1]

Reads vertices and triangle faces from <in.obj>, runs coacd.run_coacd with
preprocess_mode='off', writes each output hull as a separate `o hull_<i>` group
into <out.obj>, and prints pure decomposition time (ms) and hull count:
    COACD_MS=<float>
    COACD_HULLS=<int>
"""
import os
import sys
import time


def parse_obj(path):
    verts = []
    faces = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            if not line or line[0] == "#":
                continue
            if line.startswith("v "):
                parts = line.split()
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif line.startswith("f "):
                parts = line.split()[1:]
                idx = [int(p.split("/")[0]) - 1 for p in parts]
                for i in range(1, len(idx) - 1):
                    faces.append((idx[0], idx[i], idx[i + 1]))
    return verts, faces


def write_hulls_obj(path, parts):
    v_offset = 1
    with open(path, "w", encoding="utf-8") as f:
        for hi, (vs, fs) in enumerate(parts):
            f.write(f"o hull_{hi}\n")
            for v in vs:
                f.write(f"v {repr(float(v[0]))} {repr(float(v[1]))} {repr(float(v[2]))}\n")
            for tri in fs:
                f.write(f"f {int(tri[0]) + v_offset} {int(tri[1]) + v_offset} {int(tri[2]) + v_offset}\n")
            v_offset += len(vs)


def main():
    if len(sys.argv) not in (6, 7):
        print("Usage: run_coacd.py <in.obj> <out.obj> <threshold> <seed> <threads> [real_metric:0|1]", file=sys.stderr)
        sys.exit(2)

    in_obj = sys.argv[1]
    out_obj = sys.argv[2]
    threshold = float(sys.argv[3])
    seed = int(sys.argv[4])
    threads = int(sys.argv[5])
    real_metric = False
    if len(sys.argv) == 7:
        if sys.argv[6] not in ("0", "1"):
            print("Invalid real_metric argument (expected '0' or '1')", file=sys.stderr)
            sys.exit(2)
        real_metric = sys.argv[6] == "1"

    if threads > 0:
        os.environ["OMP_NUM_THREADS"] = str(threads)
        os.environ["OPENBLAS_NUM_THREADS"] = str(threads)
        os.environ["MKL_NUM_THREADS"] = str(threads)

    import numpy as np
    import coacd

    if hasattr(coacd, "set_log_level"):
        coacd.set_log_level("error")

    verts, faces = parse_obj(in_obj)
    if not verts or not faces:
        print("Empty input mesh", file=sys.stderr)
        sys.exit(3)

    v_arr = np.asarray(verts, dtype=np.float64)
    f_arr = np.asarray(faces, dtype=np.int32)
    mesh = coacd.Mesh(v_arr, f_arr)

    t0 = time.perf_counter()
    parts = coacd.run_coacd(
        mesh,
        threshold=threshold,
        max_convex_hull=-1,
        preprocess_mode="off",
        merge=True,
        seed=seed,
        real_metric=real_metric,
    )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    write_hulls_obj(out_obj, parts)
    print(f"COACD_MS={elapsed_ms:.3f}")
    print(f"COACD_HULLS={len(parts)}")


if __name__ == "__main__":
    main()
