#!/bin/bash
# #2736: is more exact tet research worth it? One shard: ids with (line index % shards) == shard.
# Usage: run_fidelity.sh <shard> <shards> <TetMeshBenchmark dll> <TetCdtReference dll> <ids file> <out dir> <work dir>
# Per id: MeshTetrahedralization at four fixed offsets (300 s cap each, fidelity-<shard>.csv) and the exact CDT reference (600 s, cdt-<shard>.csv,
# its quality line in quality-<shard>.csv). Meshes are fetched at run time and deleted; only numbers per id are written.
set -u
SHARD=$1; SHARDS=$2; TB=$3; REF=$4; IDS=$5; OUT=$6; MESH=$7
mkdir -p "$OUT" "$MESH"; touch "$OUT/fidelity-$SHARD.csv" "$OUT/cdt-$SHARD.csv" "$OUT/quality-$SHARD.csv"
idx=0
for id in $(cat "$IDS"); do
  case "$id" in ''|*[!0-9]*) echo "bad id: $id" >&2; exit 2;; esac
  k=$idx; idx=$((idx + 1))
  [ $((k % SHARDS)) -eq "$SHARD" ] || continue
  f=$MESH/$id.stl
  curl -fsS -L --retry 4 --retry-all-errors -m 600 -o "$f.part" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" 2>> "$MESH/curl.err" && mv "$f.part" "$f"
  rm -f "$f.part"
  if [ ! -s "$f" ]; then for ro in 600 2400 10000 40000; do echo "$id,40,$ro,MISSING_MESH" >> "$OUT/fidelity-$SHARD.csv"; done; echo "$id,MISSING_MESH" >> "$OUT/cdt-$SHARD.csv"; continue; fi
  for ro in 600 2400 10000 40000; do
    timeout -k 30 300 dotnet "$TB" fidelity "$f" "$id" 40 "$ro" > "$MESH/run.out" 2>> "$MESH/run.err"; rc=$?
    line=$(grep "^$id," "$MESH/run.out" | tail -n 1)   # the last row: with the surface distances, or without them if they ran into the cap
    if [ -z "$line" ]; then
      if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then line="$id,40,$ro,TIMEOUT"; else line="$id,40,$ro,ERROR_rc$rc"; fi
    fi
    echo "$line" >> "$OUT/fidelity-$SHARD.csv"
    echo "$line"
  done
  : > "$MESH/cdt.err"
  G3_QUALITY=1 G3_DEADLINE_S=540 timeout -k 30 600 dotnet "$REF" mesh "$f" "$id" 400 20000 > "$MESH/run.out" 2> "$MESH/cdt.err"; rc=$?
  line=$(grep "^$id," "$MESH/run.out" | tail -n 1)
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then line="$id,TIMEOUT"; elif [ -z "$line" ]; then line="$id,ERROR_rc$rc"; fi
  echo "$line" | tee -a "$OUT/cdt-$SHARD.csv"
  grep "^quality,$id," "$MESH/cdt.err" | tee -a "$OUT/quality-$SHARD.csv"
  rm -f "$f" "$MESH/run.out"
done
