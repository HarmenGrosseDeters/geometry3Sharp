#!/usr/bin/env python3
"""Black-box comparison of the lignite demo's 3D Darcy solver with MODFLOW 6 (USGS, public domain). NOT CERTIFIED, runs on GitHub runners only.

Case C1: confined aquifer, 2000 m x 2000 m x 20 m, K = 1e-4 m/s, constant head 50 m on the outer ring of cells, one pumping cell at the centre (Q = 0.01 m3/s).
MODFLOW cell centres coincide with our mesh nodes (51 x 51 nodes, 40 m apart), so heads are compared node by node.
Usage: modflow_compare.py <our_export.json> <mf6_executable> <workdir>
Exit code 1 when a pre-registered tolerance (docs/internal/design/GEOTECH_ORACLES.md section 3) fails.
"""
import json, sys
import numpy as np
import flopy

N, DX, B, K, H0, Q = 51, 40.0, 20.0, 1e-4, 50.0, 0.01
TOL_FRACTION, RMIN = 0.03, 200.0      # pre-registered: |dh| <= 3 % of the drawdown at that node, for r >= 200 m


def run_mf6(exe, ws):
    sim = flopy.mf6.MFSimulation(sim_name="c1", exe_name=exe, sim_ws=ws)
    flopy.mf6.ModflowTdis(sim, time_units="seconds", nper=1, perioddata=[(1.0, 1, 1.0)])
    flopy.mf6.ModflowIms(sim, complexity="SIMPLE", outer_dvclose=1e-10, inner_dvclose=1e-12)
    gwf = flopy.mf6.ModflowGwf(sim, modelname="c1")
    flopy.mf6.ModflowGwfdis(gwf, nlay=1, nrow=N, ncol=N, delr=DX, delc=DX, top=B, botm=0.0, xorigin=-DX / 2, yorigin=-DX / 2)
    flopy.mf6.ModflowGwfnpf(gwf, icelltype=0, k=K)
    flopy.mf6.ModflowGwfic(gwf, strt=H0)
    ring = [((0, i, j), H0) for i in range(N) for j in range(N) if i in (0, N - 1) or j in (0, N - 1)]
    flopy.mf6.ModflowGwfchd(gwf, stress_period_data=ring)
    c = N // 2
    flopy.mf6.ModflowGwfwel(gwf, stress_period_data=[((0, c, c), -Q)])
    flopy.mf6.ModflowGwfoc(gwf, head_filerecord="c1.hds", saverecord=[("HEAD", "LAST")])
    sim.write_simulation()
    ok, _ = sim.run_simulation(silent=True)
    if not ok:
        raise SystemExit("MODFLOW 6 did not converge")
    return gwf.output.head().get_data()[0]


def canary(exe, ws):
    """1D confined flow between two constant heads: the MODFLOW head must be linear (known result); otherwise the install or the harness is invalid"""
    sim = flopy.mf6.MFSimulation(sim_name="can", exe_name=exe, sim_ws=ws + "_canary")
    flopy.mf6.ModflowTdis(sim, time_units="seconds", nper=1, perioddata=[(1.0, 1, 1.0)])
    flopy.mf6.ModflowIms(sim, complexity="SIMPLE", outer_dvclose=1e-10, inner_dvclose=1e-12)
    gwf = flopy.mf6.ModflowGwf(sim, modelname="can")
    flopy.mf6.ModflowGwfdis(gwf, nlay=1, nrow=1, ncol=21, delr=10.0, delc=10.0, top=10.0, botm=0.0)
    flopy.mf6.ModflowGwfnpf(gwf, icelltype=0, k=1e-4)
    flopy.mf6.ModflowGwfic(gwf, strt=50.0)
    flopy.mf6.ModflowGwfchd(gwf, stress_period_data=[((0, 0, 0), 60.0), ((0, 0, 20), 40.0)])
    flopy.mf6.ModflowGwfoc(gwf, head_filerecord="can.hds", saverecord=[("HEAD", "LAST")])
    sim.write_simulation()
    ok, _ = sim.run_simulation(silent=True)
    h = gwf.output.head().get_data()[0, 0]
    expected = np.linspace(60.0, 40.0, 21)
    if not ok or np.abs(h - expected).max() > 1e-6:
        raise SystemExit("canary failed: MODFLOW 1D linear-head case is wrong, the run is invalid")
    print("canary OK (1D linear head)")


def main():
    canary(sys.argv[2], sys.argv[3])
    ours = np.array(json.load(open(sys.argv[1]))["headNodeGrid"], dtype=float)   # [row=y][col=x], mid-depth
    mf = run_mf6(sys.argv[2], sys.argv[3])
    assert ours.shape == mf.shape == (N, N), (ours.shape, mf.shape)
    ii, jj = np.meshgrid(np.arange(N), np.arange(N), indexing="ij")
    r = np.hypot((ii - N // 2) * DX, (jj - N // 2) * DX)
    ring = (ii == 0) | (ii == N - 1) | (jj == 0) | (jj == N - 1)   # constant-head cells: drawdown is 0 there in both solvers by construction, they carry no information
    m = (r >= RMIN) & ~ring
    s_mf = H0 - mf
    err = np.abs(ours - mf)
    ratio = err[m] / np.maximum(s_mf[m], 1e-9)
    print(f"max |dh| = {err[m].max():.3e} m, max |dh|/s = {ratio.max():.3e}, drawdown at r>=200 m (ring excluded): {s_mf[m].min():.4f}..{s_mf[m].max():.4f} m")
    # measurability guard: the drawdown must be far above the solver closure (1e-10 m) at every compared node and clearly present somewhere; the first run (49870897389) showed that
    # the farthest interior nodes next to the constant-head ring have a drawdown of only 2e-3 m, so the earlier absolute guard of 0.02 m at the minimum rejected a valid case
    if not (s_mf[m].min() > 1e-4 and s_mf[m].max() > 0.1):
        raise SystemExit("canary failed: MODFLOW drawdown is not measurable, the case is invalid")
    if ratio.max() > TOL_FRACTION:
        print("FAIL: tolerance exceeded")
        sys.exit(1)
    print("PASS")


main()
