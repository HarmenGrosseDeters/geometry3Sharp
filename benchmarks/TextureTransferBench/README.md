# TextureTransferBench

Repeatable harness for `#4634` (transferring PBR textures from `.glb` files onto unchanged, simplified, or repaired meshes with new UV maps). Code only: downloaded models, decoded raw images, and rendered contact sheets live strictly in `--data-dir` outside the repository and must be deleted after runs.

All runs should stay at or below half the machine's CPU cores (e.g. `taskset -c 0,1` on a 4-core host).

## Usage

```bash
# 1. Fetch specific permissive Objaverse models (by row index in demos/PrintPrep/data/web_random_order.csv)
#    and decode embedded PNG/JPEG textures into raw RGBA8 buffers (PIL required only here, outside C# core).
python3 benchmarks/TextureTransferBench/fetch_and_extract.py --data-dir /path/to/scratch --indices 0,6,7,8,10,11,12,13,18,19

# 2. Build the harness
dotnet build benchmarks/TextureTransferBench -c Release --no-incremental

# 3. Run Step 1 (exact-position welding before UVAtlasGenerator, Reducer, MeshRobustRepair)
python3 benchmarks/TextureTransferBench/run_batch.py --data-dir /path/to/scratch --weld exact --uv-timeout 120 --repair-timeout 90
```
