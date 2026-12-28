# ParallelReadingsTrial

Trial harness for **#4467**: measures running the plain and full orientation readings of `MeshRobustRepair` side by side (`ParallelReadings = true`, `<= 150,000` triangles) versus serial (`ParallelReadings = false`) on random Objaverse web models drawn from `demos/PrintPrep/data/web_random_order.csv` (fixed seed `20261228`, first `30` files where `FullReadingRan == true`).

- Each `(model, mode, threads)` runs in its own fresh subprocess so `VmHWM` / `PeakWorkingSet64` measures true per-run peak memory independently.
- Serial and parallel runs are interleaved (`--rounds 3`, odd median for both).
- Parity checks verify exact bit-identical `apply_ok`, `timed_out`, `ResultPath`, `ResultReason`, `ExactResolveReason`, `UsedFullReading`, vertex/triangle counts, and SHA-256 mesh hash across repeated runs and `1`, `2`, and `4` threads.
- Starts with `canary` (union of two unit boxes, expected volume `1.5`, closed, valid), printing `CANARY PASS` or exiting with code `1`.
- Models are downloaded into a temporary folder outside the repository and deleted immediately after measuring. No mesh files are committed.

## Run

```text
dotnet build benchmarks/ParallelReadingsTrial/ParallelReadingsTrial.csproj -c Release
python3 -u benchmarks/ParallelReadingsTrial/run_trial.py --seed 20261228 --target 30 --max-scan 2000 --max-tris 150000 --timeout-s 60 --rounds 3 --parity-count 10 --out results.json
```

For chunked runs, pass `--time-budget-s <seconds>` and `--resume` with the same `--out` file.

