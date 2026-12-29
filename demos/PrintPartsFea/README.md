# PrintPartsFea

Checks whether `geometry3Sharp`'s default wrap-free tetrahedral meshes (`MeshTetrahedralization` with plain defaults) are accurate enough for linear heat conduction and linear elasticity in `scikit-fem` (BSD-3).

## Files

- `PrintPartsFea.csproj` / `Program.cs`: builds `cantilever`, `rod`, `heat_sink`, and `wall_bracket` procedurally (millimeters), runs `new MeshTetrahedralization(surface)` with no size or wrap overrides, checks that `Counts["envelope"] == 1`, `Wrap == null`, and `UsedAlpha == UsedOffset == UsedFloor == 0`, prints quality/volume statistics, and exports `.tetbin` + `meta.json` outside the repository.
- `run_fea.py`: loads the exported tet meshes into `scikit-fem`, converts millimeters to meters, solves quadratic elements (`ElementTetP2` / `ElementVector(ElementTetP2())`) across uniform refinements (`mesh.refined()`, levels 0, 1, 2, skipping levels above `500,000` DOFs), and optionally dumps boundary scalar fields with `--plot-dir`.

## Usage

```bash
dotnet run --project demos/PrintPartsFea/PrintPartsFea.csproj -c Release -- --out /path/outside/repo/tets

python3 -m venv /path/outside/repo/venv
/path/outside/repo/venv/bin/pip install scikit-fem scipy numpy pillow
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 /path/outside/repo/venv/bin/python \
  demos/PrintPartsFea/run_fea.py --data /path/outside/repo/tets
```

Solver stack: `scikit-fem` and `scipy.sparse.linalg` (`spsolve` SuperLU up to `80,000` DOFs, Jacobi-preconditioned `cg` above `80,000` DOFs) — BSD-3 only, no GPL or LGPL solvers.

Generated tet meshes and field plots must stay outside the repository; no mesh or image files are committed.
