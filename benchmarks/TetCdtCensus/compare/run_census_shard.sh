#!/bin/bash
# One shard of the P4(c) step 0 census (docs/design/TET_CDT_DESIGN.md section 9; workflow .github/workflows/tet-cdt-census.yml).
# Usage: run_census_shard.sh <shard> <shards> <TetCdtCensus dll> <mesh dir> <out csv> <timeout_s> <ids file>
# For every id of the ids file with (line index % shards) == shard, one process at a time: `TetCdtCensus row <id>.stl <id>`.
# Meshes are fetched at run time (Hugging Face mirror of Thingi10K), deleted after use, never published. Rows of failed meshes:
# <id>,TIMEOUT / <id>,ERROR_rc<n> / <id>,MISSING_MESH. Resumable: ids already in the CSV are skipped.
set -u
SHARD=$1; SHARDS=$2; DLL=$3; MESH=$4; OUT=$5; TO=$6; IDS=$7
mkdir -p "$MESH" "$(dirname "$OUT")"; touch "$OUT"
idx=0
for id in $(cat "$IDS"); do
  k=$idx; idx=$((idx + 1))
  [ $((k % SHARDS)) -eq "$SHARD" ] || continue
  grep -q "^$id," "$OUT" && continue
  f=$MESH/$id.stl
  [ -s "$f" ] || curl -sS -L --retry 4 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl"
  if [ ! -s "$f" ]; then echo "$id,MISSING_MESH" >> "$OUT"; continue; fi
  timeout "$TO" dotnet "$DLL" row "$f" "$id" > "$MESH/run.out" 2> /dev/null; rc=$?
  line=$(tail -n 1 "$MESH/run.out")
  if [ "$rc" -eq 124 ]; then echo "$id,TIMEOUT" >> "$OUT"
  elif [ "$rc" -ne 0 ] || [ -z "$line" ]; then echo "$id,ERROR_rc$rc" >> "$OUT"
  else echo "$line" >> "$OUT"; fi
  rm -f "$f" "$MESH/run.out"
done
