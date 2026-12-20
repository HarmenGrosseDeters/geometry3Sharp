#!/usr/bin/env python3
"""Reproducible exact/numerical checks for docs/design/SWEPT_VOLUME_ROTATION.md (PR 2).

Zero third-party dependencies (stdlib only). Run from repo root:
    python3 docs/design/swept_volume_rotation_checks.py
"""
from decimal import Decimal, getcontext
from fractions import Fraction
import math
import random

getcontext().prec = 50


def rot_x(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c)


def rot_y(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c)


def rot_z(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2])


def sub(p, q):
    return (p[0] - q[0], p[1] - q[1], p[2] - q[2])


def cross(p, q):
    return (p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0])


def dot(p, q):
    return p[0] * q[0] + p[1] * q[1] + p[2] * q[2]


def det3(a, b, c):
    return dot(a, cross(b, c))


def orient3d_exact(a, b, c, d):
    def f3(p):
        return (Fraction(p[0]), Fraction(p[1]), Fraction(p[2]))
    fa, fb, fc, fd = f3(a), f3(b), f3(c), f3(d)
    u = (fb[0] - fa[0], fb[1] - fa[1], fb[2] - fa[2])
    v = (fc[0] - fa[0], fc[1] - fa[1], fc[2] - fa[2])
    w = (fd[0] - fa[0], fd[1] - fa[1], fd[2] - fa[2])
    det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0])
    return 1 if det > 0 else (-1 if det < 0 else 0)


def bagger288_point(slew, pitch, local_wheel_pt):
    p = rot_z(local_wheel_pt, 0.08)
    p = rot_x(p, 0.09)
    p = (p[0] + 81.0, p[1], p[2] - 18.2)
    p = rot_y(p, pitch)
    p = (p[0] + 4.0, p[1], p[2] + 30.0)
    return rot_z(p, slew)


def dist_pt_seg(p, a, b):
    ab = sub(b, a)
    ap = sub(p, a)
    ab2 = dot(ab, ab)
    if ab2 == 0.0:
        return math.sqrt(dot(ap, ap))
    t = max(0.0, min(1.0, dot(ap, ab) / ab2))
    return math.sqrt(sum((p[i] - (a[i] + t * ab[i])) ** 2 for i in range(3)))


def check_theorem_a():
    print("=== Theorem A: exact 3-tet boundary identity under rotation ===")
    cv = [
        (-0.5, -0.5, -0.5), (0.5, -0.5, -0.5), (0.5, 0.5, -0.5), (-0.5, 0.5, -0.5),
        (-0.5, -0.5, 0.5), (0.5, -0.5, 0.5), (0.5, 0.5, 0.5), (-0.5, 0.5, 0.5),
    ]
    tris = [
        (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
        (3, 0, 4), (3, 4, 7), (1, 2, 6), (1, 6, 5),
    ]
    cases = [
        ("90 deg around Z", lambda v: rot_z(v, math.pi / 2.0)),
        ("150 deg around Z + shift", lambda v: (rot_z(v, 2.618)[0] + 0.3, rot_z(v, 2.618)[1] - 0.2, rot_z(v, 2.618)[2] + 0.4)),
        ("179 deg around Z", lambda v: rot_z(v, math.radians(179.0))),
    ]
    for label, fn in cases:
        p1 = [fn(v) for v in cv]
        bal = {}

        def emit(va, vb, vc):
            if va == vb or vb == vc or vc == va:
                return
            if vb < va and vb < vc:
                x, y, z = vb, vc, va
            elif vc < va and vc < vb:
                x, y, z = vc, va, vb
            else:
                x, y, z = va, vb, vc
            key, sgn = ((x, y, z), 1) if y < z else ((x, z, y), -1)
            bal[key] = bal.get(key, 0) + sgn

        mixed, sum_pos, sum_neg = 0, 0.0, 0.0
        for a, b, c in tris:
            emit(cv[a], cv[b], cv[c])
            emit(p1[a], p1[c], p1[b])
            u, v, w = sorted((a, b, c))
            even = (a == u and b == v) or (b == u and c == v) or (c == u and a == v)
            u0, v0, w0 = cv[u], cv[v], cv[w]
            u1, v1, w1 = p1[u], p1[v], p1[w]
            tets = [(u0, v0, w0, w1), (u0, v0, w1, v1), (u0, v1, w1, u1)] if even else [(u0, w0, v0, w1), (u0, w1, v0, v1), (u0, w1, v1, u1)]
            signs = [orient3d_exact(*t) for t in tets]
            vols = [det3(sub(t[1], t[0]), sub(t[2], t[0]), sub(t[3], t[0])) / 6.0 for t in tets]
            if any(s > 0 for s in signs) and any(s < 0 for s in signs):
                mixed += 1
            for s, vl in zip(signs, vols):
                if s > 0:
                    sum_pos += vl
                elif s < 0:
                    sum_neg += vl
            for p, q, r, s in tets:
                emit(p, r, q)
                emit(p, q, s)
                emit(q, r, s)
                emit(r, p, s)
        uncancelled = sum(abs(v) for v in bal.values())
        print(f"  {label:26s}: uncancelled={uncancelled}, mixed={mixed}/12, sum_pos={sum_pos:.4f}, sum_neg={sum_neg:.4f}")


def check_r1_slanted_edge():
    print("\n=== R1: Slanted silhouette edge mid-step gap vs sagitta ===")
    a0, b0 = (1.0, -0.5, 0.0), (1.0, 0.5, 1.0)
    r_max = max(math.hypot(a0[0], a0[1]), math.hypot(b0[0], b0[1]))
    for deg in [22.5, 11.25, 5.625, 2.8125]:
        dt = math.radians(deg)
        a1, b1 = rot_z(a0, dt), rot_z(b0, dt)
        bilin = tuple(0.25 * (a0[i] + b0[i] + a1[i] + b1[i]) for i in range(3))
        n = cross(sub(b0, a0), sub(b1, a0))
        mid_gap = abs(dot(sub(bilin, a0), n)) / math.sqrt(dot(n, n))
        sag = r_max * (1.0 - math.cos(dt / 2.0))
        print(f"  dt={deg:6.4f} deg: mid_gap={mid_gap:.6e}, sag(r_max)={sag:.6e}, ratio={mid_gap/sag:.2f}x")


def check_r2_screw_and_cancel():
    print("\n=== R2: Cancellation of 1-cos(dt/2) and time-matched screw bound ===")
    dt_tiny = 1e-8
    print(f"  dt=1e-8: 1-cos(dt/2)={1.0 - math.cos(dt_tiny / 2.0):.3e} (underflows!), dt^2/8={dt_tiny * dt_tiny / 8.0:.3e}")
    worst_ratio = 0.0
    for deg in [0.1, 1, 5, 15, 30, 45, 60, 90, 120, 150, 179]:
        dt = math.radians(deg)
        a = dt / 2.0
        bound = dt * dt / 8.0
        worst = max(
            math.hypot(math.cos((2 * i / 2000.0 - 1) * a) - math.cos(a),
                       math.sin((2 * i / 2000.0 - 1) * a) - (2 * i / 2000.0 - 1) * math.sin(a))
            for i in range(2001)
        )
        worst_ratio = max(worst_ratio, worst / bound)
    print(f"  time-matched screw max(dev / (r*dt^2/8)) over (0, 179 deg]: {worst_ratio:.4f}")


def check_r3_rounding():
    print("\n=== R3: Forward rounding bound for fl(R_hat * v + p) vs 50-digit Decimal ===")
    v_bad, eps_bad = 1e-10, 0.1
    ulp_v = math.ulp(v_bad)
    err_add = abs(float(Decimal.from_float(v_bad + eps_bad) - (Decimal.from_float(v_bad) + Decimal.from_float(eps_bad))))
    print(f"  option (b) counterexample: v={v_bad}, eps={eps_bad}, 1 ulp(|v|)={ulp_v:.3e} < add_err={err_add:.3e} (UNSOUND)")

    rng = random.Random(42)
    u_mach = 2.0 ** -53
    def gamma(n): return (n * u_mach) / (1.0 - n * u_mach)
    fails, max_ratio = 0, 0.0
    for _ in range(50000):
        q = [rng.gauss(0, 1) for _ in range(4)]
        qn = math.sqrt(sum(c * c for c in q))
        q = [c / qn for c in q]
        qd = [Decimal.from_float(c) for c in q]
        qnd = sum(c * c for c in qd).sqrt()
        qw, qx, qy, qz = [c / qnd for c in qd]
        R_ex = [
            [Decimal(1) - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), Decimal(1) - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), Decimal(1) - 2 * (qx * qx + qy * qy)],
        ]
        fw, fx, fy, fz = q
        R_fl = [
            [1.0 - 2.0 * (fy * fy + fz * fz), 2.0 * (fx * fy - fz * fw), 2.0 * (fx * fz + fy * fw)],
            [2.0 * (fx * fy + fz * fw), 1.0 - 2.0 * (fx * fx + fz * fz), 2.0 * (fy * fz - fx * fw)],
            [2.0 * (fx * fz - fy * fw), 2.0 * (fy * fz + fx * fw), 1.0 - 2.0 * (fx * fx + fy * fy)],
        ]
        dn = abs(sum(c * c for c in q) - 1.0)
        dR_bound = 4.0 * dn + 16.0 * u_mach
        v = [rng.uniform(-1e4, 1e4) for _ in range(3)]
        p = [rng.uniform(-1e5, 1e5) for _ in range(3)]
        res_fl = [(R_fl[i][0] * v[0] + R_fl[i][1] * v[1] + R_fl[i][2] * v[2]) + p[i] for i in range(3)]
        vd, pd = [Decimal.from_float(c) for c in v], [Decimal.from_float(c) for c in p]
        res_ex = [R_ex[i][0] * vd[0] + R_ex[i][1] * vd[1] + R_ex[i][2] * vd[2] + pd[i] for i in range(3)]
        err = max(float(abs(Decimal.from_float(res_fl[i]) - res_ex[i])) for i in range(3))
        v1 = sum(abs(c) for c in v)
        bnd = max(
            (gamma(3) + u_mach * (1.0 + gamma(3))) * sum(abs(R_fl[i][j]) * abs(v[j]) for j in range(3))
            + u_mach * abs(p[i]) + (1.0 + gamma(3)) * (1.0 + u_mach) * dR_bound * v1
            for i in range(3)
        )
        if err > bnd:
            fails += 1
        if bnd > 0:
            max_ratio = max(max_ratio, err / bnd)
    print(f"  50,000 random unit quaternions: fails={fails}, max(err/bound)={max_ratio:.4f}")


def check_r7_bagger_full_wheel():
    print("\n=== R7: Bagger 288 full wheel (cants 0.08/0.09, +-1.7 m width) ===")
    r_boom_max, r_xy_max, best_pt = 0.0, 0.0, None
    for i in range(3600):
        th = 2.0 * math.pi * i / 3600.0
        for ly in (-1.7, 1.7):
            p = rot_z((10.8 * math.cos(th), ly, 10.8 * math.sin(th)), 0.08)
            p = rot_x(p, 0.09)
            rel = (p[0] + 81.0, p[1], p[2] - 18.2)
            rb = math.sqrt(dot(rel, rel))
            if rb > r_boom_max:
                r_boom_max = rb
                best_pt = (10.8 * math.cos(th), ly, 10.8 * math.sin(th))
            r_xy_max = max(r_xy_max, math.hypot(rel[0] + 4.0, rel[1]))
    ws, wp = math.radians(50.0), math.radians(10.0)
    r_xy_cons = 4.0 + r_boom_max
    a_bound = ws * ws * r_xy_cons + 2.0 * abs(ws * wp) * r_boom_max + wp * wp * r_boom_max
    print(f"  r_boom_max={r_boom_max:.4f} m, r_xy_max(level)={r_xy_max:.4f} m, pivot+r_boom={r_xy_cons:.4f} m, ||a||_bound={a_bound:.4f} m/unit^2")
    for n in [2, 4, 8, 16, 32, 64]:
        dt = 1.0 / n
        max_lin = 0.0
        for k in range(n):
            t0, t1 = k * dt, (k + 1) * dt
            a = bagger288_point(ws * t0, math.radians(-5.0) + wp * t0, best_pt)
            b = bagger288_point(ws * t1, math.radians(-5.0) + wp * t1, best_pt)
            for j in range(1, 40):
                u = j / 40.0
                t = t0 + u * dt
                pm = bagger288_point(ws * t, math.radians(-5.0) + wp * t, best_pt)
                lin = tuple((1.0 - u) * a[c] + u * b[c] for c in range(3))
                max_lin = max(max_lin, math.sqrt(dot(sub(pm, lin), sub(pm, lin))))
        bnd = (dt * dt / 8.0) * a_bound
        print(f"  N={n:2d}: max_lin_dev={max_lin:.6f} m, taylor_bound={bnd:.6f} m, tightness={bnd/max_lin:.3f}x")


def check_twist_and_sector():
    print("\n=== Section 5: Twisted quad & sector deficit ===")
    r1, r2, w, total_a = 1.0, 2.0, 0.5, math.pi / 2.0
    r_out = math.hypot(r2, w)
    prev = None
    for n in [2, 4, 8, 16, 32, 64]:
        dt = total_a / n
        deficit = n * 0.5 * r_out * r_out * (dt - math.sin(dt))
        ratio = (prev / deficit) if prev else float("nan")
        prev = deficit
        print(f"  sector N={n:2d}: deficit={deficit:.6e}, ratio={ratio:5.3f}")

    a0, b0 = (1.0, -0.5, 0.0), (1.0, 0.5, 1.0)
    prev_sum = None
    for n in [4, 8, 16, 32, 64]:
        dt = total_a / n
        a1, b1 = rot_z(a0, dt), rot_z(b0, dt)
        vol_one = abs(det3(sub(b0, a0), sub(b1, a0), sub(a1, a0))) / 6.0
        vol_sum = n * vol_one
        ratio = (prev_sum / vol_sum) if prev_sum else float("nan")
        prev_sum = vol_sum
        print(f"  twist  N={n:2d}: vol_one={vol_one:.6e}, N*vol={vol_sum:.6e}, ratio={ratio:5.3f}")


if __name__ == "__main__":
    check_theorem_a()
    check_r1_slanted_edge()
    check_r2_screw_and_cancel()
    check_r3_rounding()
    check_r7_bagger_full_wheel()
    check_twist_and_sector()
