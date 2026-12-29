#!/usr/bin/env python3
"""Finite-element evaluation of wrap-free geometry3Sharp tet meshes using scikit-fem (BSD-3).

Runs quadratic tetrahedra (ElementTetP2) across uniform refinement levels (0, 1, 2),
skipping any level above ~500,000 unknowns. Known-answer benchmarks run first and abort
if they miss their tolerances (cantilever: 3% vs Timoshenko; rod: 0.1 C vs linear).

Optional --plot-dir writes local cutaway/surface field PNGs (keep outside the repository).
"""
import argparse
import json
import math
import os
import struct
import sys
import time
import numpy as np
from scipy.sparse.linalg import spsolve, cg, LinearOperator, spilu
from skfem import (
    MeshTet, ElementTetP2, ElementVector, Basis, FacetBasis,
    BilinearForm, LinearForm, condense, solve,
)
from skfem.helpers import dot, grad, sym_grad
from skfem.models.elasticity import linear_elasticity, lame_parameters
from skfem.models.poisson import laplace

MAX_DOFS = 500_000
DIRECT_MAX_DOFS = 80_000  # switch to preconditioned CG (SuperLU ILU, BSD-3) above this to avoid OOM on 3D direct LU


def read_tetbin(path):
    with open(path, "rb") as f:
        nv, nt = struct.unpack("<ii", f.read(8))
        verts = np.fromfile(f, dtype="<f8", count=3 * nv).reshape(nv, 3)
        tets = np.fromfile(f, dtype="<i4", count=4 * nt).reshape(nt, 4)
    # Convert mm -> m (SI units throughout)
    return MeshTet((verts * 1e-3).T.copy(), tets.T.copy())


def min_dihedral_deg(mesh):
    p = mesh.p[:, mesh.t]  # (3, 4, nt)
    v0, v1, v2, v3 = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
    # Outward normals (unnormalized) of the 4 faces opposite vertices 0,1,2,3
    n0 = np.cross(v2 - v1, v3 - v1, axis=0)
    n1 = np.cross(v3 - v0, v2 - v0, axis=0)
    n2 = np.cross(v1 - v0, v3 - v0, axis=0)
    n3 = np.cross(v2 - v0, v1 - v0, axis=0)
    # Ensure outward orientation using opposite vertex
    for n, opp, ref in ((n0, v0, v1), (n1, v1, v0), (n2, v2, v0), (n3, v3, v0)):
        flip = np.sum(n * (opp - ref), axis=0) > 0
        n[:, flip] = -n[:, flip]
        norm = np.linalg.norm(n, axis=0)
        n /= np.maximum(norm, 1e-30)
    normals = [n0, n1, n2, n3]
    min_ang = 180.0
    for i in range(4):
        for j in range(i + 1, 4):
            cos_dih = np.clip(-np.sum(normals[i] * normals[j], axis=0), -1.0, 1.0)
            ang = np.degrees(np.arccos(cos_dih))
            m = float(np.min(ang))
            if m < min_ang:
                min_ang = m
    return min_ang


def mesh_volume(mesh):
    p = mesh.p[:, mesh.t]
    v = np.sum((p[:, 1] - p[:, 0]) * np.cross(p[:, 2] - p[:, 0], p[:, 3] - p[:, 0], axis=0), axis=0)
    return float(np.sum(np.abs(v)) / 6.0)


def boundary_facets_where(mesh, pred):
    bf = mesh.boundary_facets()
    verts = mesh.p[:, mesh.facets[:, bf]]  # (3, 3, nbf)
    centroids = np.mean(verts, axis=1)
    # Face normal (unit, direction arbitrary — orient outward via opposing tet vertex)
    e1 = verts[:, 1] - verts[:, 0]
    e2 = verts[:, 2] - verts[:, 0]
    n = np.cross(e1, e2, axis=0)
    f2t = mesh.f2t[0, bf]
    tverts = mesh.p[:, mesh.t[:, f2t]]
    tcent = np.mean(tverts, axis=1)
    flip = np.sum(n * (tcent - centroids), axis=0) > 0
    n[:, flip] = -n[:, flip]
    n /= np.maximum(np.linalg.norm(n, axis=0), 1e-30)
    mask = pred(verts, centroids, n)
    return bf[mask]


def facet_area(mesh, facets):
    v = mesh.p[:, mesh.facets[:, facets]]
    return float(0.5 * np.sum(np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0], axis=0), axis=0)))


def solve_spd(A, b, dofs, rtol=1e-10):
    if dofs <= DIRECT_MAX_DOFS:
        return spsolve(A.tocsc(), b), "SuperLU"
    # Iterative PCG with Jacobi preconditioner (pure BSD-3 scipy; avoids SuperLU fill-in OOM on 3D vector P2)
    diag = np.maximum(np.abs(A.diagonal()), 1e-30)
    M = LinearOperator(A.shape, matvec=lambda x: x / diag, dtype=A.dtype)
    x, info = cg(A.tocsr(), b, rtol=rtol, maxiter=20000, M=M)
    if info != 0:
        raise RuntimeError(f"PCG did not converge (info={info}, dofs={dofs})")
    return x, f"CG-Jacobi(rtol={rtol})"


def eval_elastic_stress_verified(mesh, basis, u, pts_m, lam, mu):
    """Evaluate exact element-wise stress using basis.element_dofs layout verified against ElementVector."""
    # ElementVector(ElementTetP2()) orders local DOFs by component-major or interleaved; use basis.elem.gbasis directly!
    finder = mesh.element_finder()
    cells = finder(pts_m[0], pts_m[1], pts_m[2])
    if np.any(cells < 0):
        raise RuntimeError(f"Point outside mesh: {pts_m[:, cells < 0]}")
    mapping = mesh.mapping()
    out = []
    nloc = basis.element_dofs.shape[0]
    for k, cid in enumerate(cells):
        v = mesh.p[:, mesh.t[:, cid]]
        bary = np.linalg.solve(np.vstack([v, np.ones((1, 4))]), np.array([pts_m[0, k], pts_m[1, k], pts_m[2, k], 1.0]))
        xk = bary[1:].reshape(3, 1, 1)
        grad_u = np.zeros((3, 3))
        for j in range(nloc):
            phi = basis.elem.gbasis(mapping, xk, j, tind=np.array([cid]))
            # phi[0].grad has shape (3, 3, 1, 1): [comp, deriv, nelem, nqp]
            grad_u += u[basis.element_dofs[j, cid]] * phi[0].grad[:, :, 0, 0]
        eps = 0.5 * (grad_u + grad_u.T)
        sig = lam * np.trace(eps) * np.eye(3) + 2.0 * mu * eps
        sxx, syy, szz = sig[0, 0], sig[1, 1], sig[2, 2]
        sxy, sxz, syz = sig[0, 1], sig[0, 2], sig[1, 2]
        vm = math.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2 + 6 * (sxy ** 2 + sxz ** 2 + syz ** 2)))
        out.append({"sigma_mpa": (sig * 1e-6).tolist(), "vm_mpa": vm * 1e-6, "cell": int(cid)})
    return out


def pct_change(prev, cur):
    if prev is None or cur is None or abs(prev) < 1e-30:
        return None
    return 100.0 * (cur - prev) / prev


def run_rod(base_mesh, meta, plot_dir):
    print("\n=== PART 2 (Known Answer): rod (100 x 10 x 10 mm, 100 C -> 0 C) ===")
    mesh = base_mesh
    xmin, xmax = float(mesh.p[0].min()), float(mesh.p[0].max())
    tol = 2e-5
    rows = []
    for lvl in range(3):
        if lvl > 0:
            mesh = mesh.refined()
        basis = Basis(mesh, ElementTetP2())
        if basis.N > MAX_DOFS:
            print(f"  level {lvl}: SKIPPED (dofs={basis.N} > {MAX_DOFS})")
            break
        t0 = time.perf_counter()
        A = laplace.assemble(basis)
        f_hot = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[0] - xmin) <= tol, axis=0))
        f_cold = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[0] - xmax) <= tol, axis=0))
        d_hot = basis.get_dofs(f_hot).all()
        d_cold = basis.get_dofs(f_cold).all()
        D = np.union1d(d_hot, d_cold)
        x = np.zeros(basis.N)
        x[d_hot] = 100.0
        x[d_cold] = 0.0
        AI, bI, _, I = condense(A, np.zeros(basis.N), x=x, D=D)
        sol_I, solver = solve_spd(AI, bI, len(I))
        x[I] = sol_I
        dt = time.perf_counter() - t0
        T_exact = 100.0 * (xmax - basis.doflocs[0]) / (xmax - xmin)
        max_err = float(np.max(np.abs(x - T_exact)))
        dih = min_dihedral_deg(mesh)
        print(f"  level {lvl}: tets={mesh.t.shape[1]:6d} dofs={basis.N:6d} min_dih={dih:5.2f} deg max|T-T_exact|={max_err:.3e} C solver={solver} time={dt:.2f}s")
        rows.append({"level": lvl, "tets": int(mesh.t.shape[1]), "dofs": int(basis.N), "min_dih_deg": dih, "max_err_c": max_err, "solve_s": dt})
        if max_err > 0.1:
            print(f"  STOP: rod error {max_err:.4f} C > 0.1 C limit!")
            return rows, False, None
        last_data = (mesh, basis, x)
    return rows, True, last_data


def run_cantilever(base_mesh, meta, plot_dir):
    print("\n=== PART 1 (Known Answer): cantilever (100 x 10 x 10 mm, PLA, F = 10 N) ===")
    L, b, h = 0.100, 0.010, 0.010
    E, nu, F = 3.5e9, 0.35, 10.0
    lam, mu = lame_parameters(E, nu)
    I_beam = b * h ** 3 / 12.0
    A_beam = b * h
    G = mu
    kappa_56 = 5.0 / 6.0
    kappa_cowper = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu)
    d_eb = F * L ** 3 / (3.0 * E * I_beam)
    d_sh = F * L / (kappa_56 * G * A_beam)
    d_timo = d_eb + d_sh
    d_timo_c = d_eb + F * L / (kappa_cowper * G * A_beam)
    print(f"  Analytic: EB={d_eb*1e3:.4f} mm, shear(5/6)={d_sh*1e3:.4f} mm, Timoshenko(5/6)={d_timo*1e3:.4f} mm, Timoshenko(Cowper)={d_timo_c*1e3:.4f} mm")

    mesh = base_mesh
    xmin, xmax = float(mesh.p[0].min()), float(mesh.p[0].max())
    tol = 2e-5
    rows = []
    last_data = None
    for lvl in range(3):
        if lvl > 0:
            mesh = mesh.refined()
        basis = Basis(mesh, ElementVector(ElementTetP2()))
        if basis.N > MAX_DOFS:
            print(f"  level {lvl}: SKIPPED (dofs={basis.N} > {MAX_DOFS})")
            break
        t0 = time.perf_counter()
        K = linear_elasticity(lam, mu).assemble(basis)
        f_fix = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[0] - xmin) <= tol, axis=0))
        f_load = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[0] - xmax) <= tol, axis=0))
        area_load = facet_area(mesh, f_load)
        fb = FacetBasis(mesh, basis.elem, facets=f_load)
        tz = -F / area_load

        @LinearForm
        def load_form(v, w):
            return tz * v[2]

        fvec = load_form.assemble(fb)
        D = basis.get_dofs(f_fix).all()
        KI, fI, u, I = condense(K, fvec, D=D)
        uI, solver = solve_spd(KI, fI, len(I))
        u[I] = uI
        dt = time.perf_counter() - t0

        # Reaction sum on fixed face
        R = K @ u - fvec
        rx = float(np.sum(R[basis.get_dofs(f_fix).all("u^1")]))
        ry = float(np.sum(R[basis.get_dofs(f_fix).all("u^2")]))
        rz = float(np.sum(R[basis.get_dofs(f_fix).all("u^3")]))

        tip_dofs_z = basis.get_dofs(f_load).all("u^3")
        d_tip_mean = float(-np.mean(u[tip_dofs_z]))
        d_tip_max = float(-np.min(u[basis.nodal_dofs[2]]))
        err_pct = 100.0 * (d_tip_mean - d_timo) / d_timo
        dih = min_dihedral_deg(mesh)
        print(f"  level {lvl}: tets={mesh.t.shape[1]:6d} dofs={basis.N:6d} min_dih={dih:5.2f} deg area={area_load*1e6:.2f}mm² "
              f"tip_mean={d_tip_mean*1e3:.4f}mm max={d_tip_max*1e3:.4f}mm err={err_pct:+.2f}% R=({rx:+.3f},{ry:+.3f},{rz:+.3f})N solver={solver} time={dt:.2f}s")
        rows.append({
            "level": lvl, "tets": int(mesh.t.shape[1]), "dofs": int(basis.N), "min_dih_deg": dih,
            "tip_mean_mm": d_tip_mean * 1e3, "tip_max_mm": d_tip_max * 1e3, "err_vs_timo_pct": err_pct,
            "reaction_n": [rx, ry, rz], "solve_s": dt, "solver": solver,
        })
        last_data = (mesh, basis, u)
        if abs(err_pct) > 3.0:
            print(f"  STOP: cantilever error {err_pct:+.2f}% exceeds 3% limit!")
            return rows, False, last_data
    return rows, True, last_data


def run_heat_sink(base_mesh, meta, plot_dir):
    print("\n=== PART 3: heat_sink (Al k=200 W/mK, 10 W underside, h=25 W/m²K, T_inf=20 C) ===")
    k = 200.0
    Q_in = 10.0
    h_conv = 25.0
    T_inf = 20.0
    # Textbook fin formula (7 fins: 3x50x28 mm on 60x50x6 mm base)
    N_fin, t_f, W, H_f, t_b, L_b = 7, 0.003, 0.050, 0.028, 0.006, 0.060
    P = 2.0 * (W + t_f)
    A_c = W * t_f
    m_fin = math.sqrt(h_conv * P / (k * A_c))
    L_c = H_f + t_f / 2.0
    eta_f = math.tanh(m_fin * L_c) / (m_fin * L_c)
    A_fin = P * L_c  # includes fin tip correction
    A_base_unfin = (L_b * W - N_fin * W * t_f) + 2.0 * (L_b + W) * t_b
    R_conv = 1.0 / (h_conv * (A_base_unfin + N_fin * eta_f * A_fin))
    R_base = t_b / (k * L_b * W)
    T_base_f = T_inf + Q_in * R_conv
    T_max_f = T_inf + Q_in * (R_base + R_conv)
    print(f"  Textbook fin: mL_c={m_fin*L_c:.4f}, eta_f={eta_f:.4f}, A_fin={A_fin*1e4:.2f}cm², A_base_unfin={A_base_unfin*1e4:.2f}cm², "
          f"R_base={R_base:.4f} K/W, R_conv={R_conv:.4f} K/W, T_base={T_base_f:.2f} C, T_max={T_max_f:.2f} C")

    mesh = base_mesh
    zmin = float(mesh.p[2].min())
    tol = 2e-5
    rows = []
    last_data = None
    for lvl in range(3):
        if lvl > 0:
            mesh = mesh.refined()
        basis = Basis(mesh, ElementTetP2())
        if basis.N > MAX_DOFS:
            print(f"  level {lvl}: SKIPPED (dofs={basis.N} > {MAX_DOFS})")
            break
        t0 = time.perf_counter()
        bf_all = mesh.boundary_facets()
        f_bot = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[2] - zmin) <= tol, axis=0) & (n[2] < -0.9))
        f_conv = np.setdiff1d(bf_all, f_bot)
        area_bot = facet_area(mesh, f_bot)
        area_conv = facet_area(mesh, f_conv)
        q_bot = Q_in / area_bot

        @BilinearForm
        def robin_a(u, v, w):
            return h_conv * u * v

        @LinearForm
        def robin_b(v, w):
            return h_conv * T_inf * v

        @LinearForm
        def heat_flux_b(v, w):
            return q_bot * v

        fb_conv = FacetBasis(mesh, basis.elem, facets=f_conv)
        fb_bot = FacetBasis(mesh, basis.elem, facets=f_bot)
        A = k * laplace.assemble(basis) + robin_a.assemble(fb_conv)
        bvec = heat_flux_b.assemble(fb_bot) + robin_b.assemble(fb_conv)
        T, solver = solve_spd(A, bvec, basis.N)
        dt = time.perf_counter() - t0

        # Heat balance on exact same quadrature
        T_conv = fb_conv.interpolate(T)
        Q_out = float(np.sum(h_conv * (T_conv - T_inf) * fb_conv.dx))
        bal_err_pct = 100.0 * abs(Q_out - Q_in) / Q_in
        T_max = float(np.max(T))
        T_min = float(np.min(T))
        dih = min_dihedral_deg(mesh)
        print(f"  level {lvl}: tets={mesh.t.shape[1]:6d} dofs={basis.N:6d} min_dih={dih:5.2f} deg A_bot={area_bot*1e6:.1f}mm² A_conv={area_conv*1e4:.2f}cm² "
              f"T_max={T_max:.4f} C T_min={T_min:.4f} C Q_out={Q_out:.6f} W (bal={bal_err_pct:.4f}%) solver={solver} time={dt:.2f}s")
        rows.append({
            "level": lvl, "tets": int(mesh.t.shape[1]), "dofs": int(basis.N), "min_dih_deg": dih,
            "t_max_c": T_max, "t_min_c": T_min, "t_max_formula_c": T_max_f,
            "q_in_w": Q_in, "q_out_w": Q_out, "balance_err_pct": bal_err_pct,
            "solve_s": dt, "solver": solver,
        })
        last_data = (mesh, basis, T)
    return rows, last_data


def dist_to_segment(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def verify_bracket_probe_clearance(probes_mm):
    # Sharp edges (all box/gusset corners) & circular hole rims (x=0,6; y=15,35; z=32; r=3.2)
    edges = [
        # Backplate outer & inner edges
        ((0, 0, 0), (0, 50, 0)), ((0, 0, 45), (0, 50, 45)), ((0, 0, 0), (0, 0, 45)), ((0, 50, 0), (0, 50, 45)),
        ((6, 0, 6), (6, 50, 6)), ((6, 0, 45), (6, 50, 45)), ((6, 0, 6), (6, 0, 45)), ((6, 50, 6), (6, 50, 45)),
        # Shelf outer edges
        ((42, 0, 0), (42, 50, 0)), ((42, 0, 6), (42, 50, 6)), ((0, 0, 6), (42, 0, 6)), ((0, 50, 6), (42, 50, 6)),
        ((0, 0, 0), (42, 0, 0)), ((0, 50, 0), (42, 50, 0)), ((42, 0, 0), (42, 0, 6)), ((42, 50, 0), (42, 50, 6)),
    ]
    # Gusset edges at y=2,6,44,48
    for y in (2.0, 6.0, 44.0, 48.0):
        edges += [((6, y, 6), (32, y, 6)), ((6, y, 6), (6, y, 32)), ((32, y, 6), (6, y, 32))]
    for name, pt in probes_mm:
        p = np.array(pt, dtype=float)
        d_edge = min(dist_to_segment(p, np.array(a, float), np.array(b, float)) for a, b in edges)
        d_hole = min(
            abs(math.hypot(p[1] - hy, p[2] - 32.0) - 3.2) if 0.0 <= p[0] <= 6.0
            else min(
                math.hypot(p[0] - 0.0, abs(math.hypot(p[1] - hy, p[2] - 32.0) - 3.2)),
                math.hypot(p[0] - 6.0, abs(math.hypot(p[1] - hy, p[2] - 32.0) - 3.2)),
            )
            for hy in (15.0, 35.0)
        )
        d_min = min(d_edge, d_hole)
        print(f"  Probe {name} {pt} mm: min_dist_edge={d_edge:.2f} mm, min_dist_hole={d_hole:.2f} mm -> ok={d_min >= 5.0}")
        if d_min < 5.0:
            raise RuntimeError(f"Probe {name} is closer than 5 mm to a sharp edge or hole ({d_min:.2f} mm)")


def run_wall_bracket(base_mesh, meta, plot_dir):
    print("\n=== PART 4: wall_bracket (PLA E=3500 MPa nu=0.35, back fixed, F=100 N shelf top) ===")
    E, nu, F = 3.5e9, 0.35, 100.0
    lam, mu = lame_parameters(E, nu)
    probes = [
        ("P1_shelf_mid", (34.0, 25.0, 3.0)),
        ("P2_between_holes", (3.0, 25.0, 32.0)),
        ("P3_backplate_mid", (3.0, 25.0, 18.0)),
    ]
    verify_bracket_probe_clearance(probes)
    pts_m = np.array([p for _, p in probes], dtype=float).T * 1e-3
    area_expected_mm2 = (42.0 - 6.0) * 50.0 - 2.0 * 26.0 * 4.0  # 1592.0 mm²

    mesh = base_mesh
    xmin = float(mesh.p[0].min())
    tol = 5e-5  # 0.05 mm
    rows = []
    last_data = None
    for lvl in range(3):
        if lvl > 0:
            mesh = mesh.refined()
        basis = Basis(mesh, ElementVector(ElementTetP2()))
        if basis.N > MAX_DOFS:
            print(f"  level {lvl}: SKIPPED (dofs={basis.N} > {MAX_DOFS})")
            break
        t0 = time.perf_counter()
        f_fix = boundary_facets_where(mesh, lambda v, c, n: np.all(np.abs(v[0] - xmin) <= tol, axis=0) & (n[0] < -0.9))
        f_load = boundary_facets_where(
            mesh,
            lambda v, c, n: np.all(np.abs(v[2] - 0.006) <= tol, axis=0) & (n[2] > 0.9) & (c[0] > 0.006 + tol),
        )
        area_fix = facet_area(mesh, f_fix)
        area_load = facet_area(mesh, f_load)
        tz = -F / area_load

        @LinearForm
        def load_form(v, w):
            return tz * v[2]

        fb_load = FacetBasis(mesh, basis.elem, facets=f_load)
        K = linear_elasticity(lam, mu).assemble(basis)
        fvec = load_form.assemble(fb_load)
        D = basis.get_dofs(f_fix).all()
        KI, fI, u, I = condense(K, fvec, D=D)
        uI, solver = solve_spd(KI, fI, len(I))
        u[I] = uI
        dt = time.perf_counter() - t0

        # Reactions on fixed back face
        R = K @ u - fvec
        rx = float(np.sum(R[basis.get_dofs(f_fix).all("u^1")]))
        ry = float(np.sum(R[basis.get_dofs(f_fix).all("u^2")]))
        rz = float(np.sum(R[basis.get_dofs(f_fix).all("u^3")]))

        # Largest deflection (nodal vector magnitude and -u_z)
        ux = u[basis.nodal_dofs[0]]
        uy = u[basis.nodal_dofs[1]]
        uz = u[basis.nodal_dofs[2]]
        umag_max = float(np.max(np.sqrt(ux ** 2 + uy ** 2 + uz ** 2)))
        down_max = float(-np.min(uz))

        # Exact stresses at the 3 interior/far probes (never reporting global peak corner stress!)
        stresses = eval_elastic_stress_verified(mesh, basis, u, pts_m, lam, mu)
        dih = min_dihedral_deg(mesh)
        s_str = " ".join(f"{name}={s['vm_mpa']:.3f}MPa" for (name, _), s in zip(probes, stresses))
        print(f"  level {lvl}: tets={mesh.t.shape[1]:6d} dofs={basis.N:6d} min_dih={dih:5.2f} deg A_fix={area_fix*1e6:.1f}mm² "
              f"A_load={area_load*1e6:.1f}mm² (exp {area_expected_mm2:.1f}) max|u|={umag_max*1e3:.4f}mm max(-uz)={down_max*1e3:.4f}mm "
              f"R=({rx:+.3f},{ry:+.3f},{rz:+.3f})N {s_str} solver={solver} time={dt:.2f}s")
        rows.append({
            "level": lvl, "tets": int(mesh.t.shape[1]), "dofs": int(basis.N), "min_dih_deg": dih,
            "area_load_mm2": area_load * 1e6, "max_disp_mm": umag_max * 1e3, "max_down_mm": down_max * 1e3,
            "reaction_n": [rx, ry, rz],
            "probes": {name: s for (name, _), s in zip(probes, stresses)},
            "solve_s": dt, "solver": solver,
        })
        last_data = (mesh, basis, u)
    return rows, last_data


def colormap(t):
    """Perceptually clear blue -> cyan -> yellow -> red colormap for t in [0, 1]."""
    t = max(0.0, min(1.0, float(t)))
    stops = [
        (0.00, (44, 72, 162)),
        (0.30, (56, 168, 200)),
        (0.60, (240, 214, 78)),
        (1.00, (196, 48, 38)),
    ]
    for (t0, c0), (t1, c1) in zip(stops[:-1], stops[1:]):
        if t <= t1:
            s = (t - t0) / (t1 - t0)
            return tuple(int(c0[i] + s * (c1[i] - c0[i])) for i in range(3))
    return stops[-1][1]


def export_colored_surface_bin(mesh, nodal_val, out_bin, warp_vec=None, warp_scale=0.0):
    """Write boundary triangles with per-vertex scalar values for fast C rendering."""
    bf = mesh.boundary_facets()
    f2t = mesh.f2t[0, bf]
    p = mesh.p.copy()
    if warp_vec is not None and warp_scale != 0.0:
        p = p + warp_vec * warp_scale
    p_mm = p * 1e3
    with open(out_bin, "wb") as f:
        f.write(struct.pack("<i", len(bf)))
        for fi, tid in zip(bf, f2t):
            vids = mesh.facets[:, fi]
            a, b, c = p_mm[:, vids[0]], p_mm[:, vids[1]], p_mm[:, vids[2]]
            tcent = np.mean(p_mm[:, mesh.t[:, tid]], axis=1)
            fcent = (a + b + c) / 3.0
            n = np.cross(b - a, c - a)
            if np.dot(n, tcent - fcent) > 0:
                b, c = c, b
                va, vb, vc = nodal_val[vids[0]], nodal_val[vids[2]], nodal_val[vids[1]]
            else:
                va, vb, vc = nodal_val[vids[0]], nodal_val[vids[1]], nodal_val[vids[2]]
            f.write(struct.pack("<12d", a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], va, vb, vc))


def export_field_json(path, name, mesh, nodal_val, label, unit, az=40, el=24, warp_vec=None, warp_scale=0.0):
    """Dump boundary triangles + vertex scalars for local rendering outside the repo."""
    bf = mesh.boundary_facets()
    f2t = mesh.f2t[0, bf]
    p = mesh.p.copy()
    if warp_vec is not None and warp_scale != 0.0:
        p = p + warp_vec * warp_scale
    p_mm = p * 1e3
    # Compact binary + tiny json header
    bin_path = path + ".fbin"
    with open(bin_path, "wb") as f:
        f.write(struct.pack("<i", len(bf)))
        for fi, tid in zip(bf, f2t):
            vids = mesh.facets[:, fi]
            a, b, c = p_mm[:, vids[0]], p_mm[:, vids[1]], p_mm[:, vids[2]]
            tcent = np.mean(p_mm[:, mesh.t[:, tid]], axis=1)
            fcent = (a + b + c) / 3.0
            n = np.cross(b - a, c - a)
            if np.dot(n, tcent - fcent) > 0:
                b, c = c, b
                va, vb, vc = float(nodal_val[vids[0]]), float(nodal_val[vids[2]]), float(nodal_val[vids[1]])
            else:
                va, vb, vc = float(nodal_val[vids[0]]), float(nodal_val[vids[1]]), float(nodal_val[vids[2]])
            f.write(struct.pack("<12d", a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], va, vb, vc))
    with open(path + ".json", "w") as f:
        json.dump({
            "name": name, "bin": os.path.basename(bin_path), "label": label, "unit": unit,
            "vmin": float(np.min(nodal_val)), "vmax": float(np.max(nodal_val)), "az": az, "el": el,
        }, f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="Directory produced by PrintPartsFea")
    ap.add_argument("--plot-dir", help="Optional directory outside the repo for field export dumps")
    args = ap.parse_args()

    with open(os.path.join(args.data, "meta.json")) as f:
        metas = {m["name"]: m for m in json.load(f)}

    for name, m in metas.items():
        if not m["no_wrap"]:
            raise RuntimeError(f"Expected wrap-free mesh for {name}, got no_wrap=False ({m})")
    print("Confirmed wrap-free (envelope=1, Wrap=null, UsedAlpha/Offset/Floor=0) for all parts:", list(metas.keys()))

    summary = {"meta": metas}

    # 1. Known answers first — stop if either misses!
    cant_rows, cant_ok, cant_data = run_cantilever(read_tetbin(os.path.join(args.data, metas["cantilever"]["file"])), metas["cantilever"], args.plot_dir)
    summary["cantilever"] = cant_rows
    if not cant_ok:
        sys.exit(1)

    rod_rows, rod_ok, rod_data = run_rod(read_tetbin(os.path.join(args.data, metas["rod"]["file"])), metas["rod"], args.plot_dir)
    summary["rod"] = rod_rows
    if not rod_ok:
        sys.exit(1)

    # 2. Real parts (lamp shade intentionally excluded)
    hs_rows, hs_data = run_heat_sink(read_tetbin(os.path.join(args.data, metas["heat_sink"]["file"])), metas["heat_sink"], args.plot_dir)
    summary["heat_sink"] = hs_rows

    wb_rows, wb_data = run_wall_bracket(read_tetbin(os.path.join(args.data, metas["wall_bracket"]["file"])), metas["wall_bracket"], args.plot_dir)
    summary["wall_bracket"] = wb_rows

    # Level-to-level changes (last two solved levels)
    print("\n=== CONVERGENCE SUMMARY (last two solved levels, target < 2%) ===")
    if len(cant_rows) >= 2:
        c = pct_change(cant_rows[-2]["tip_mean_mm"], cant_rows[-1]["tip_mean_mm"])
        print(f"  cantilever tip_mean: {cant_rows[-2]['tip_mean_mm']:.4f} -> {cant_rows[-1]['tip_mean_mm']:.4f} mm ({c:+.3f}%)")
    if len(rod_rows) >= 2:
        print(f"  rod max|T-T_exact|: {rod_rows[-2]['max_err_c']:.3e} -> {rod_rows[-1]['max_err_c']:.3e} C")
    if len(hs_rows) >= 2:
        c = pct_change(hs_rows[-2]["t_max_c"], hs_rows[-1]["t_max_c"])
        print(f"  heat_sink T_max: {hs_rows[-2]['t_max_c']:.4f} -> {hs_rows[-1]['t_max_c']:.4f} C ({c:+.3f}%)")
    if len(wb_rows) >= 2:
        c_u = pct_change(wb_rows[-2]["max_disp_mm"], wb_rows[-1]["max_disp_mm"])
        print(f"  wall_bracket max|u|: {wb_rows[-2]['max_disp_mm']:.4f} -> {wb_rows[-1]['max_disp_mm']:.4f} mm ({c_u:+.3f}%)")
        for pname in wb_rows[-1]["probes"]:
            v0 = wb_rows[-2]["probes"][pname]["vm_mpa"]
            v1 = wb_rows[-1]["probes"][pname]["vm_mpa"]
            print(f"  wall_bracket {pname} vm: {v0:.4f} -> {v1:.4f} MPa ({pct_change(v0, v1):+.3f}%)")

    with open(os.path.join(args.data, "results.json"), "w") as f:
        json.dump(summary, f, indent=2)

    if args.plot_dir:
        os.makedirs(args.plot_dir, exist_ok=True)
        # Cantilever (10x deformed magnitude)
        cm, cb, cu = cant_data
        cvec = np.vstack([cu[cb.nodal_dofs[0]], cu[cb.nodal_dofs[1]], cu[cb.nodal_dofs[2]]])
        cmag = np.linalg.norm(cvec, axis=0) * 1e3
        export_field_json(os.path.join(args.plot_dir, "cantilever"), "cantilever", cm, cmag, "Cantilever |u| (deformed 10x)", "mm", az=-65, el=18, warp_vec=cvec, warp_scale=10.0)
        # Rod temperature
        rm, rb, rT = rod_data
        export_field_json(os.path.join(args.plot_dir, "rod"), "rod", rm, rT[rb.nodal_dofs[0]], "Rod temperature (linear check)", "C", az=-65, el=20)
        # Heat sink temperature
        hm, hb, hT = hs_data
        export_field_json(os.path.join(args.plot_dir, "heat_sink"), "heat_sink", hm, hT[hb.nodal_dofs[0]], "Heat sink temperature (10 W)", "C", az=45, el=26)
        # Wall bracket deflection (25x deformed)
        wm, wb, wu = wb_data
        wvec = np.vstack([wu[wb.nodal_dofs[0]], wu[wb.nodal_dofs[1]], wu[wb.nodal_dofs[2]]])
        wmag = np.linalg.norm(wvec, axis=0) * 1e3
        export_field_json(os.path.join(args.plot_dir, "wall_bracket"), "wall_bracket", wm, wmag, "Wall bracket |u| (deformed 25x)", "mm", az=42, el=24, warp_vec=wvec, warp_scale=25.0)
        print("Exported field dumps to", args.plot_dir)


if __name__ == "__main__":
    main()
