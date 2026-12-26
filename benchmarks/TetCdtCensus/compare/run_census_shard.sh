#!/bin/bash
# One shard of the P4(c) step 0 census (docs/internal/design/TET_CDT_DESIGN.md section 9; workflow .github/workflows/tet-cdt-census.yml).
# Usage: run_census_shard.sh <shard> <shards> <TetCdtCensus dll> <mesh dir> <out csv> <timeout_s> <ids file>
# For every id of the ids file with (line index % shards) == shard, one process at a time: `TetCdtCensus row <id>.stl <id>`.
# Meshes are fetched at run time (Hugging Face mirror of Thingi10K), deleted after use, never published. Rows of failed meshes:
# <id>,TIMEOUT (exit 124, or 137 after the kill) / <id>,ERROR_rc<n> / <id>,MISSING_MESH / <id>,NOT_REACHED (time budget G3_CENSUS_BUDGET_S, default 19800 s, used up). Resumable: ids already in the CSV are skipped.
set -u
SHARD=$1; SHARDS=$2; DLL=$3; MESH=$4; OUT=$5; TO=$6; IDS=$7
START=$SECONDS; BUDGET=${G3_CENSUS_BUDGET_S:-19800}   # after BUDGET seconds the remaining ids get NOT_REACHED rows (the summary calls the run invalid)
mkdir -p "$MESH" "$(dirname "$OUT")"; touch "$OUT"
idx=0
for id in $(cat "$IDS"); do
  case "$id" in ''|*[!0-9]*) echo "bad id: $id" >&2; exit 2;; esac
  k=$idx; idx=$((idx + 1))
  [ $((k % SHARDS)) -eq "$SHARD" ] || continue
  grep -q "^$id," "$OUT" && continue
  if [ $((SECONDS - START)) -gt "$BUDGET" ]; then echo "$id,NOT_REACHED" >> "$OUT"; continue; fi
  f=$MESH/$id.stl
  if [ ! -s "$f" ]; then
    curl -fsS -L --retry 4 --retry-all-errors -m 600 -o "$f.part" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" 2>> "$MESH/curl.err" && mv "$f.part" "$f"
    rm -f "$f.part"
  fi
  if [ ! -s "$f" ]; then echo "$id,MISSING_MESH" >> "$OUT"; continue; fi
  timeout -k 30 "$TO" dotnet "$DLL" row "$f" "$id" > "$MESH/run.out" 2>> "$MESH/run.err"; rc=$?
  line=$(tail -n 1 "$MESH/run.out")
  case "$line" in "$id,"*) ;; *) line="";; esac
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then echo "$id,TIMEOUT" >> "$OUT"
  elif [ "$rc" -ne 0 ] || [ -z "$line" ]; then echo "$id,ERROR_rc$rc" >> "$OUT"
  else echo "$line" >> "$OUT"; fi
  rm -f "$f" "$MESH/run.out"
done
