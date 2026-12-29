# PrintPartsFea

Checks whether `geometry3Sharp`'s default wrap-free tetrahedral meshes (`MeshTetrahedralization` with plain defaults) are accurate enough for linear heat conduction and linear elasticity in `scikit-fem` (BSD-3).

## Files

- `PrintPartsFea.csproj` / `Program.cs`: builds `cantilever`, `rod`, `heat_sink`, and `wall_bracket` procedurally (millimeters), runs `new MeshTetrahedralization(surface)` with no size or wrap overrides, checks that `Counts["envelope"] == 1`, `Wrap == null`, and `UsedAlpha == UsedOffset == UsedFloor == 0`, prints quality/volume statistics, and exports `.tetbin` + `meta.json` (defaults to a temporary folder outside the repository).
- `run_fea.py`: loads whichever parts are present in `meta.json` into `scikit-fem`, converts millimeters to meters, and solves quadratic elements (`ElementTetP2` / `ElementVector(ElementTetP2())`) across uniform refinements (`mesh.refined()`, levels 0, 1, 2, skipping levels above `500,000` DOFs).

## Usage

```bash
dotnet run --project demos/PrintPartsFea/PrintPartsFea.csproj -c Release -- --out /path/outside/repo/tets

python3 -m venv /path/outside/repo/venv
/path/outside/repo/venv/bin/pip install scikit-fem scipy numpy
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 /path/outside/repo/venv/bin/python \
  demos/PrintPartsFea/run_fea.py --data /path/outside/repo/tets
```

Pass `--part all|cantilever|rod|heatsink|bracket` to run a single part; `run_fea.py` runs only the parts listed in `meta.json`.

Solver stack: `scikit-fem` and `scipy.sparse.linalg` (`spsolve` SuperLU up to `80,000` DOFs, Jacobi-preconditioned `cg` above `80,000` DOFs) — BSD-3 only, no GPL or LGPL solvers.

Generated tet meshes must stay outside the repository; no mesh or image files are committed.

## Loads, boundary conditions, and expected results

Meshing (`MeshTetrahedralization`, plain defaults — all four confirmed wrap-free):

| Part | Status | No-Wrap | Verts | Tets | Min / Max Dihedral (deg) | Vol Err (%) | Mesh (ms) |
| --- | --- | :---: | ---: | ---: | ---: | ---: | ---: |
| `cantilever` | `Success` | yes | 182 | 500 | 19.92 / 142.98 | 0.0000 | 1802 |
| `rod` | `Success` | yes | 182 | 500 | 19.92 / 142.98 | 0.0000 | 903 |
| `heat_sink` | `Success` | yes | 1726 | 5298 | 15.84 / 143.12 | -0.0020 | 4761 |
| `wall_bracket` | `Success` | yes | 957 | 3257 | 14.65 / 148.68 | +0.0179 | 2127 |

### Outside-answer checks (test mesh accuracy)

1. **`cantilever`** (`100 x 10 x 10 mm`, PLA `E = 3,500 MPa`, `nu = 0.35`, `x = 0` clamped, `10 N` down on `x = 100 mm`):
   - Timoshenko reference (`kappa = 5/6`): `1.1521 mm` (Cowper: `1.1519 mm`).
   - L0 `1.1347 mm` (`-1.51%`, `3,060` DOFs, `0.86 s`) -> L1 `1.1394 mm` (`-1.11%`, `20,001` DOFs, `4.96 s`) -> L2 `1.1407 mm` (`-0.99%`, `143,535` DOFs, `137.25 s`).
   - **Verdict: PASS** (`-0.99%` vs Timoshenko, L1->L2 `+0.119%`).
2. **`heat_sink`** (`60 x 50 x 6 mm` base + seven `3 x 50 x 28 mm` fins, Al `k = 200 W/(m·K)`, `10 W` uniform on underside, `h = 25 W/(m²·K)` to `20 °C` air on all other faces):
   - Textbook fin formula: `T_max = 36.35 °C` (`eta_f = 0.9751`).
   - L0 `T_max = 36.4386 °C` (`10,315` DOFs, `0.38 s`) -> L1 `36.4422 °C` (`69,277` DOFs, `12.77 s`); L2 skipped (`502,681 > 500,000` DOFs).
   - **Verdict: PASS** (L0->L1 `+0.010%`, `+0.09 °C` above the 1D fin estimate).

### Solver and setup checks (exact by construction in `ElementTetP2` / Galerkin)

These verify boundary conditions, units, and assembly rather than mesh quality:

- **`rod`** (`100 x 10 x 10 mm`, `100 °C` at `x = 0`, `0 °C` at `x = 100 mm`, insulated sides): linear field lies exactly in the `P2` space (`max |T - T_exact| = 8.95e-13 .. 2.11e-11 °C` across L0–L2).
- **`heat_sink` heat balance:** `Q_out = 10.000000 W` (`0.0000%` error vs `10 W` input).
- **`wall_bracket` reaction balance:** `R = (+0.000, -0.000, +100.000) N` vs `100 N` applied load.

### Real-part elasticity (`wall_bracket`)

`PLA E = 3,500 MPa`, `nu = 0.35`, back face `x = 0` clamped, `100 N` downward spread evenly over the shelf top (`1592.0 mm²`). Peak corner stress is intentionally not reported.

- **Deflection:** L0 `max|u| = 0.0637 mm` (`17,817` DOFs, `6.60 s`) -> L1 `0.0646 mm` (`123,009` DOFs, `69.64 s`, **`+1.404%`**, **PASS**). L2 skipped (`908,181 > 500,000` DOFs).
- **Registered mid-thickness probes (unchanged, L0 -> L1, target `< 2%`):**
  - `P1_shelf_mid (34, 25, 3)`: `0.1397 -> 0.1371 MPa` (`-1.914%`, PASS)
  - `P2_between_holes (3, 25, 32)`: `0.0069 -> 0.0072 MPa` (**`+4.894%`, missed `< 2%`** in a near-zero stress zone between the two holes)
  - `P3_backplate_mid (3, 25, 18)`: `0.0621 -> 0.0608 MPa` (**`-2.068%`, missed `< 2%`** by `0.068` percentage points)
- **Face probes 0.05 mm below each face (added after the original run to capture bending stress, L0 -> L1):**
  - `P1_shelf_bot (34, 25, 0.05)`: `1.2004 -> 1.2210 MPa` (`+1.716%`)
  - `P1_shelf_top (34, 25, 5.95)`: `0.9458 -> 0.9687 MPa` (`+2.424%`)
  - `P2_between_holes_x0 (0.05, 25, 32)`: `0.0090 -> 0.0089 MPa` (`-0.610%`)
  - `P2_between_holes_x6 (5.95, 25, 32)`: `0.0074 -> 0.0067 MPa` (`-9.799%`)
  - `P3_backplate_x0 (0.05, 25, 18)`: `0.0796 -> 0.0730 MPa` (`-8.344%`)
  - `P3_backplate_x6 (5.95, 25, 18)`: `0.0585 -> 0.0585 MPa` (`+0.028%`)

Because the registered mid-thickness probes lie near the neutral plane of bending, `P1_shelf_mid` (`0.137 MPa`) is about one ninth of the bending stress at the shelf underside (`1.221 MPa`).
