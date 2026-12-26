#!/usr/bin/env python3
"""Reproducible exact/numerical checks for docs/internal/design/SWEPT_VOLUME_ROTATION.md (PR 2).

Zero third-party dependencies (stdlib only). Run from repo root:
    python3 docs/internal/design/swept_volume_rotation_checks.py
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

    def run_batch(label, non_unit):
        fails, max_ratio = 0, 0.0
        for _ in range(25000):
            scale = rng.uniform(0.1, 10.0) if non_unit else 1.0
            raw = [rng.gauss(0, 1) * scale for _ in range(4)]
            qn = math.sqrt(sum(c * c for c in raw))
            q = [c / qn for c in raw]
            # Exact Decimal normalized quaternion from the SAME input raw (when non_unit) or q (when unit)
            src = raw if non_unit else q
            qd = [Decimal.from_float(c) for c in src]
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
            lo_n, hi_n = 0.0, 0.0
            for c in q:
                cc = c * c
                lo_n = max(0.0, math.nextafter(lo_n + max(0.0, math.nextafter(cc, -math.inf)), -math.inf))
                hi_n = math.nextafter(hi_n + math.nextafter(cc, math.inf), math.inf)
            dn = max(0.0, math.nextafter(1.0 - lo_n, math.inf), math.nextafter(hi_n - 1.0, math.inf))
            # Include normalization componentwise error (~4u) when raw was non-unit
            dR_bound = 4.0 * dn + (32.0 if non_unit else 16.0) * u_mach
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
        print(f"  {label}: 25,000 trials, fails={fails}, max(err/bound)={max_ratio:.4f}")

    run_batch("stored unit quaternions", non_unit=False)
    run_batch("non-unit quaternions [0.1,10]", non_unit=True)


def check_r7_bagger_full_wheel():
    print("\n=== R7: Bagger 288 full wheel (cants 0.08/0.09, +-1.7 m width) ===")
    r_boom_sampled, r_xy_max, best_pt = 0.0, 0.0, None
    for i in range(3600):
        th = 2.0 * math.pi * i / 3600.0
        for ly in (-1.7, 1.7):
            p = rot_z((10.8 * math.cos(th), ly, 10.8 * math.sin(th)), 0.08)
            p = rot_x(p, 0.09)
            rel = (p[0] + 81.0, p[1], p[2] - 18.2)
            rb = math.sqrt(dot(rel, rel))
            if rb > r_boom_sampled:
                r_boom_sampled = rb
                best_pt = (10.8 * math.cos(th), ly, 10.8 * math.sin(th))
            r_xy_max = max(r_xy_max, math.hypot(rel[0] + 4.0, rel[1]))
    # Exact triangle-inequality upper bound (zero sampling): ||relHub|| + ||wheelLocalMax||
    r_hub_boom = math.hypot(81.0, 18.2)
    r_wheel_local = math.hypot(10.8, 1.7)
    r_boom_upper = r_hub_boom + r_wheel_local
    ws, wp = math.radians(50.0), math.radians(10.0)
    r_xy_upper = 4.0 + r_boom_upper
    a_bound = ws * ws * r_xy_upper + 2.0 * abs(ws * wp) * r_boom_upper + wp * wp * r_boom_upper
    print(f"  r_boom_sampled={r_boom_sampled:.4f} m, r_boom_upper(triangle)={r_boom_upper:.4f} m, r_xy_max(level)={r_xy_max:.4f} m, pivot+r_boom_upper={r_xy_upper:.4f} m, ||a||_bound={a_bound:.4f} m/unit^2")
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


def check_fix_a_and_b():
    print("\n=== Fix A: axis-free bound (L*dt^2)/(16*sin(dt/2)) <= (pi/16)*dt*L ===")
    worst_jordan = 0.0
    worst_tight = 0.0
    for deg in [0.001, 0.1, 5, 15, 45, 90, 135, 179]:
        dt = math.radians(deg)
        r = 1.0
        L = 2.0 * r * math.sin(dt / 2.0)
        exact_bound = r * dt * dt / 8.0
        jordan_bound = (math.pi / 16.0) * dt * L
        tight_bound = (L * dt / 8.0) * min(math.pi / 2.0, 1.0 / (1.0 - dt * dt / 24.0))
        worst_jordan = max(worst_jordan, exact_bound / jordan_bound)
        worst_tight = max(worst_tight, exact_bound / tight_bound)
        assert exact_bound <= jordan_bound + 1e-15
        assert exact_bound <= tight_bound + 1e-15
    print(f"  checked (0, 179 deg]: max(exact/jordan)={worst_jordan:.4f}, max(exact/tight)={worst_tight:.4f}")

    print("\n=== Fix B: exact Hausdorff excess d(p, T(t_alpha)(q_bar)) <= eps_k + 0.5*dtheta*diam(f) ===")
    rng = random.Random(7)
    fails, max_ratio = 0, 0.0
    for _ in range(50000):
        # Random triangle in 3D, random screw step up to 179 deg + pitch
        f = [tuple(rng.uniform(-3.0, 3.0) for _ in range(3)) for _ in range(3)]
        dt = rng.uniform(1e-4, math.radians(179.0))
        pitch = rng.uniform(-5.0, 5.0)
        def screw(v, u):
            r = rot_z(v, u * dt)
            return (r[0], r[1], r[2] + u * pitch)
        f0 = [screw(v, 0.0) for v in f]
        f1 = [screw(v, 1.0) for v in f]
        # Random point in conv(f0 U f1)
        def rand_bary():
            a, b = rng.random(), rng.random()
            if a + b > 1.0:
                a, b = 1.0 - a, 1.0 - b
            return (a, b, 1.0 - a - b)
        l0, l1 = rand_bary(), rand_bary()
        alpha = rng.random()
        p = tuple(
            (1.0 - alpha) * sum(l0[j] * f0[j][c] for j in range(3))
            + alpha * sum(l1[j] * f1[j][c] for j in range(3))
            for c in range(3)
        )
        # Blended face point q_bar at t_alpha = alpha
        q_bar = tuple((1.0 - alpha) * sum(l0[j] * f[j][c] for j in range(3)) + alpha * sum(l1[j] * f[j][c] for j in range(3)) for c in range(3))
        true_pt = screw(q_bar, alpha)
        dist = math.sqrt(dot(sub(p, true_pt), sub(p, true_pt)))
        centroid = tuple(sum(f[j][c] for j in range(3)) / 3.0 for c in range(3))
        r_cent = math.hypot(centroid[0], centroid[1])
        eps_k = r_cent * dt * dt / 8.0
        diam_f = max(math.sqrt(dot(sub(f[i], f[j]), sub(f[i], f[j]))) for i in range(3) for j in range(i + 1, 3))
        bnd = eps_k + 0.5 * dt * diam_f
        if dist > bnd + 1e-12:
            fails += 1
        if bnd > 0:
            max_ratio = max(max_ratio, dist / bnd)
    print(f"  50,000 random screw triangles: fails={fails}, max(dist/bound)={max_ratio:.4f}")


def check_item2_trig_free_angle():
    print("\n=== Item 2: trig-free angle bound dtheta <= 2 * min(s/w, (pi/2)*s) ===")
    worst_ratio = 0.0
    max_at_179 = 0.0
    sample_degs = [1e-6, 0.01, 0.1, 1.0, 5.0, 15.0, 45.0, 90.0, 100.92, 135.0, 179.0, 179.9]
    grid = sorted(set(sample_degs + [round(0.05 * i, 2) for i in range(1, 3599)]))
    for deg in grid:
        dt = math.radians(deg)
        s = math.sin(dt / 2.0)
        w = math.cos(dt / 2.0)
        bnd = 2.0 * min(s / w, (math.pi / 2.0) * s)
        assert dt <= bnd + 1e-15, f"failed at {deg} deg: {dt} > {bnd}"
        ratio = bnd / dt
        worst_ratio = max(worst_ratio, ratio)
        if abs(deg - 179.0) < 1e-9:
            max_at_179 = bnd
        if deg in (0.01, 5.0, 45.0, 90.0, 100.92, 179.0, 179.9):
            print(f"  dt={deg:6.2f} deg: exact={dt:.6f}, bound={bnd:.6f}, bound/exact={ratio:.4f}x")
    print(f"  checked (0, 179.9 deg]: 0 fails, worst bound/exact={worst_ratio:.4f}x, at 179 deg={max_at_179:.6f} rad (< pi={math.pi:.6f})")

    # Rounded quaternion checks (F1-F4): interval delta_n, scaled norm, halfPiUp, delta_q=16u, NaN-safe refusal
    def norm_sq_delta(q):
        lo_n, hi_n = 0.0, 0.0
        for c in q:
            cc = c * c
            lo_n = max(0.0, math.nextafter(lo_n + max(0.0, math.nextafter(cc, -math.inf)), -math.inf))
            hi_n = math.nextafter(hi_n + math.nextafter(cc, math.inf), math.inf)
        return max(0.0, math.nextafter(1.0 - lo_n, math.inf), math.nextafter(hi_n - 1.0, math.inf))

    def scaled_l2_up(vec):
        m = max(abs(x) for x in vec)
        if m == 0.0:
            return 0.0
        _, exp = math.frexp(m)
        hi = 0.0
        for x in vec:
            s_x = math.ldexp(x, -exp)
            hi = math.nextafter(hi + math.nextafter(s_x * s_x, math.inf), math.inf)
        return math.nextafter(math.ldexp(math.nextafter(math.sqrt(hi), math.inf), exp), math.inf)

    def dtheta_up_or_none(q_hat, delta_q=0.0):
        if not all(math.isfinite(c) for c in q_hat):
            return None
        w, qx, qy, qz = q_hat if q_hat[0] >= 0.0 else [-c for c in q_hat]
        dn = norm_sq_delta((w, qx, qy, qz))
        if not (dn < 1.0):
            return None
        lo1 = math.nextafter(1.0 - dn, -math.inf)
        hi1 = math.nextafter(1.0 + dn, math.inf)
        if not (lo1 > 0.0):
            return None
        sqrt_lo = math.nextafter(math.sqrt(lo1), -math.inf)
        sqrt_hi = math.nextafter(math.sqrt(hi1), math.inf)
        if not (sqrt_lo > 0.0):
            return None
        s_norm = math.nextafter(scaled_l2_up((qx, qy, qz)) / sqrt_lo, math.inf)
        s_plus = math.nextafter(s_norm + delta_q, math.inf)
        w_norm = math.nextafter(w / sqrt_hi, -math.inf)
        w_minus = max(0.0, math.nextafter(w_norm - delta_q, -math.inf))
        if not (w_minus > 0.0):
            return None
        half_pi_up = math.nextafter(math.pi, math.inf) / 2.0
        b1 = math.nextafter(s_plus / w_minus, math.inf)
        b2 = math.nextafter(half_pi_up * s_plus, math.inf)
        dt_plus = math.nextafter(2.0 * min(b1, b2), math.inf)
        if not (dt_plus < math.pi):
            return None
        return dt_plus

    # F2 counterexamples: naive abs(fl(normSq)-1) underestimates exact error
    for label, q_ce in [("(1, 2^-27, 0, 0)", (1.0, 2.0 ** -27, 0.0, 0.0)),
                        ("(1, 1.2*2^-26, 0, 0)", (1.0, 1.2 * 2.0 ** -26, 0.0, 0.0))]:
        qd = [Decimal.from_float(c) for c in q_ce]
        exact_dn = float(abs(sum(c * c for c in qd) - Decimal(1)))
        got_dn = norm_sq_delta(q_ce)
        assert got_dn >= exact_dn, f"F2 failed on {label}: {got_dn} < {exact_dn}"
    # F3 tiny component underflow test
    q_tiny = (1.0, 1e-165, 0.0, 0.0)
    dt_tiny = dtheta_up_or_none(q_tiny, 0.0)
    assert dt_tiny is not None and dt_tiny >= 2e-165, f"F3 failed: {dt_tiny}"
    # F1 refusal checks: w=0, corrupted norm (delta_n>=1), NaN
    assert dtheta_up_or_none((0.0, 1.0, 0.0, 0.0)) is None
    assert dtheta_up_or_none((2.0, 0.0, 0.0, 0.0)) is None
    assert dtheta_up_or_none((float("nan"), 0.0, 0.0, 0.0)) is None
    # F4 random non-unit quaternions across wide scale range with delta_q = 16u
    u_mach = 2.0 ** -53
    dq_nu = math.nextafter(16.0 * u_mach, math.inf)
    rng = random.Random(123)
    nu_checked, nu_fails = 0, 0
    for _ in range(10000):
        exp = rng.randint(-100, 100)
        raw = [math.ldexp(rng.gauss(0.0, 1.0), exp) for _ in range(4)]
        rn = scaled_l2_up(raw)
        if rn == 0.0:
            continue
        q_hat = [c / rn for c in raw]
        if q_hat[0] < 0.0:
            q_hat = [-c for c in q_hat]
        # Exact angle from raw
        rd = [Decimal.from_float(c) for c in raw]
        rnd = sum(c * c for c in rd).sqrt()
        wd = abs(rd[0]) / rnd
        sd = (sum(c * c for c in rd[1:]).sqrt()) / rnd
        exact_dt = 2.0 * math.atan2(float(sd), float(wd))
        got = dtheta_up_or_none(q_hat, dq_nu)
        if got is None:
            continue  # conservative refusal near pi is allowed
        nu_checked += 1
        if exact_dt > got:
            nu_fails += 1
    assert nu_fails == 0, f"F4 failed: {nu_fails}/{nu_checked}"
    # Opus point 8: subnormal scaled_l2_up must not round down on (5e-324, 5e-324, 0)
    sub_got = scaled_l2_up((5e-324, 5e-324, 0.0))
    assert sub_got >= 5e-324 * math.sqrt(2.0), f"subnormal scaled_l2_up failed: {sub_got}"
    # Opus point 3: relative quaternion fl(conj(q_k) * q_{k+1}) product error bound delta_prod
    # Matches SWEPT_VOLUME_ROTATION.md §4.4:
    #   ||u - v||_2 <= 2*gamma_4, normalizing amplifies by <= 2 => delta_prod = roundUp(4*gamma_4 + 4*Double.Epsilon)
    #   plus 32u when q_k, q_{k+1} were normalized from non-unit Frame3d inputs (16u each).
    def qmul_fl(a, b):
        return (
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        )

    def qmul_dec(a, b):
        return (
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        )

    gamma4 = (4.0 * u_mach) / (1.0 - 4.0 * u_mach)
    d_prod = math.nextafter(4.0 * gamma4 + 4.0 * 5e-324, math.inf)
    d_prod_nu = math.nextafter(d_prod + 32.0 * u_mach, math.inf)
    prod_checked, prod_fails, prod_neg_w = 0, 0, 0
    for trial in range(10000):
        non_unit_pair = (trial % 4 == 3)
        raw0 = [rng.gauss(0.0, 1.0) for _ in range(4)]
        rn0 = scaled_l2_up(raw0)
        q0 = [c / rn0 for c in raw0]
        if trial % 2 == 0:
            # Tiny perturbation step down to 1e-16 (tests u / dtheta regime!)
            eps_step = 10.0 ** rng.uniform(-16.0, -2.0)
            raw1 = [q0[i] + rng.gauss(0.0, eps_step) for i in range(4)]
        else:
            raw1 = [rng.gauss(0.0, 1.0) for _ in range(4)]
        rn1 = scaled_l2_up(raw1)
        q1 = [c / rn1 for c in raw1]
        if non_unit_pair:
            # Exercise non-unit input normalization delta_q = d_prod + 32u
            q0_in, q1_in = q0, q1
            q0_ex, q1_ex = raw0, raw1
            dq_use = d_prod_nu
        else:
            q0_in, q1_in = q0, q1
            q0_ex, q1_ex = q0, q1
            dq_use = d_prod
        q0c = (q0_in[0], -q0_in[1], -q0_in[2], -q0_in[3])
        qr_fl = qmul_fl(q0c, q1_in)
        if qr_fl[0] < 0.0:
            prod_neg_w += 1
            qr_fl = tuple(-c for c in qr_fl)
        # Exact relative angle between q0_ex and q1_ex
        d0 = [Decimal.from_float(c) for c in q0_ex]
        d1 = [Decimal.from_float(c) for c in q1_ex]
        n0 = sum(c * c for c in d0).sqrt()
        n1 = sum(c * c for c in d1).sqrt()
        d0 = [c / n0 for c in d0]
        d1 = [c / n1 for c in d1]
        d0c = (d0[0], -d0[1], -d0[2], -d0[3])
        qr_ex = qmul_dec(d0c, d1)
        wd = abs(qr_ex[0])
        sd = sum(c * c for c in qr_ex[1:]).sqrt()
        exact_dt = 2.0 * math.atan2(float(sd), float(wd))
        got = dtheta_up_or_none(qr_fl, dq_use)
        if got is None:
            continue
        prod_checked += 1
        if exact_dt > got:
            prod_fails += 1
    assert prod_neg_w > 0, "expected negative raw w_rel cases to be exercised"
    assert prod_fails == 0, f"Opus pt 3 failed: {prod_fails}/{prod_checked}"
    print(f"  rounded checks (F1-F4): F2/F3/refusals OK, non-unit [2^-100,2^100] checked={nu_checked}, fails={nu_fails}")
    print(f"  opus pt 3 & 8: subnormal OK, conj(q_k)*q_{{k+1}} (unit/non-unit, neg_w={prod_neg_w}, tiny 1e-16) checked={prod_checked}, fails={prod_fails}")


def check_item1_fromcurve_oscillation():
    print("\n=== Item 1: FromCurve oscillation dtheta_k with c = 1 (25,000 random curved segments) ===")
    rng = random.Random(101)
    fails, max_ratio = 0, 0.0
    grid_u = [i / 40.0 for i in range(41)]

    def mat_mul(A, B):
        return [
            [sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)
        ]

    def mat_vec(R, v):
        return tuple(R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3))

    def Rz(a):
        c, s = math.cos(a), math.sin(a)
        return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]

    def Rx(a):
        c, s = math.cos(a), math.sin(a)
        return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]

    def rot_angle(A, B):
        tr = sum(A[i][j] * B[i][j] for i in range(3) for j in range(3))
        c = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
        return math.acos(c)

    def rand_bary():
        a, b = rng.random(), rng.random()
        if a + b > 1.0:
            a, b = 1.0 - a, 1.0 - b
        return (a, b, 1.0 - a - b)

    for _ in range(25000):
        f = [tuple(rng.uniform(-3.0, 3.0) for _ in range(3)) for _ in range(3)]
        a1 = rng.uniform(-2.0, 2.0)
        beta = rng.uniform(-0.8, 0.8)
        p0 = [rng.uniform(-5.0, 5.0) for _ in range(3)]
        v0 = [rng.uniform(-2.0, 2.0) for _ in range(3)]
        ap = [rng.uniform(-3.0, 3.0) for _ in range(3)]
        sp = [rng.uniform(-1.0, 1.0) for _ in range(3)]

        def curve_R(u):
            return mat_mul(Rz(a1 * u), Rx(beta * math.sin(math.pi * u)))

        def curve_T(u, pt):
            rv = mat_vec(curve_R(u), pt)
            s = math.sin(math.pi * u)
            return tuple(rv[c] + p0[c] + v0[c] * u + 0.5 * ap[c] * u * u + sp[c] * s for c in range(3))

        f0 = [curve_T(0.0, v) for v in f]
        f1 = [curve_T(1.0, v) for v in f]
        l0, l1 = rand_bary(), rand_bary()
        alpha = rng.random()
        p = tuple(
            (1.0 - alpha) * sum(l0[j] * f0[j][c] for j in range(3))
            + alpha * sum(l1[j] * f1[j][c] for j in range(3))
            for c in range(3)
        )
        q_bar = tuple(
            (1.0 - alpha) * sum(l0[j] * f[j][c] for j in range(3))
            + alpha * sum(l1[j] * f[j][c] for j in range(3))
            for c in range(3)
        )
        true_pt = curve_T(alpha, q_bar)
        dist = math.sqrt(dot(sub(p, true_pt), sub(p, true_pt)))

        # Certified analytical bound on ||T''(u)(centroid)||_2 / 8
        cent = tuple(sum(f[j][c] for j in range(3)) / 3.0 for c in range(3))
        cent_norm = math.sqrt(dot(cent, cent))
        w_max = abs(a1) + math.pi * abs(beta)
        dw_max = abs(a1) * math.pi * abs(beta) + math.pi * math.pi * abs(beta)
        ap_norm = math.sqrt(sum(c * c for c in ap))
        sp_norm = math.sqrt(sum(c * c for c in sp))
        accel_cent = (dw_max + w_max * w_max) * cent_norm + ap_norm + math.pi * math.pi * sp_norm
        eps_k = accel_cent / 8.0

        # Oscillation sup_{s,t in [0,1]} ∠(R(s), R(t)) (grid including 0, alpha, 1)
        Rs = [curve_R(u) for u in grid_u] + [curve_R(alpha)]
        dtheta_osc = 0.0
        for i in range(len(Rs)):
            Ri = Rs[i]
            for j in range(i + 1, len(Rs)):
                ang = rot_angle(Ri, Rs[j])
                if ang > dtheta_osc:
                    dtheta_osc = ang
        diam_f = max(math.sqrt(dot(sub(f[i], f[j]), sub(f[i], f[j]))) for i in range(3) for j in range(i + 1, 3))
        bnd = eps_k + 1.0 * dtheta_osc * diam_f
        if dist > bnd + 1e-12:
            fails += 1
        if bnd > 0:
            max_ratio = max(max_ratio, dist / bnd)
    print(f"  25,000 random curved segments: fails={fails}, max(dist/bound)={max_ratio:.4f}")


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
    check_fix_a_and_b()
    check_item2_trig_free_angle()
    check_item1_fromcurve_oscillation()
    check_twist_and_sector()
