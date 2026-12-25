#!/bin/bash
# One shard of the P4(c) step 1 run on Thingi10K (docs/internal/design/TET_CDT_DESIGN.md section 9; workflow .github/workflows/tet-cdt-step1.yml).
# Usage: run_step1_shard.sh <shard> <shards> <TetCdtReference dll> <mesh dir> <out csv> <timeout_s> <ids file> <max_verts> <split cap>
# Same structure as the census shard script: ids with (line index % shards) == shard, one process at a time, meshes fetched at run time and deleted,
# rows of failed meshes <id>,TIMEOUT / <id>,ERROR_rc<n> / <id>,MISSING_MESH / <id>,NOT_REACHED (time budget G3_STEP1_BUDGET_S, default 19800 s).
set -u
SHARD=$1; SHARDS=$2; DLL=$3; MESH=$4; OUT=$5; TO=$6; IDS=$7; MAXV=$8; CAP=$9
START=$SECONDS; BUDGET=${G3_STEP1_BUDGET_S:-19800}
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
  : > "$MESH/run.err"
  export G3_DEADLINE_S=$(( TO > 90 ? TO - 60 : TO / 2 ))   # the program reports its stage before the hard timeout
  timeout -k 30 "$TO" dotnet "$DLL" mesh "$f" "$id" "$MAXV" "$CAP" > "$MESH/run.out" 2>> "$MESH/run.err"; rc=$?   # exit code 137 after the kill is mapped to TIMEOUT below but can also be an out-of-memory kill of the runner
  line=$(tail -n 1 "$MESH/run.out")
  case "$line" in "$id,"*) ;; *) line="";; esac
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then echo "$id,TIMEOUT" >> "$OUT"
  elif [ "$rc" -ne 0 ] || [ -z "$line" ]; then echo "$id,ERROR_rc$rc" >> "$OUT"; { echo "== $id rc $rc"; tail -c 3000 "$MESH/run.err"; } >> "$(dirname "$OUT")/errors-$SHARD.txt"
  else echo "$line" >> "$OUT"; fi
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then { echo "== $id rc $rc (timeout or kill)"; tail -c 500 "$MESH/run.err"; } >> "$(dirname "$OUT")/errors-$SHARD.txt"; fi
  rm -f "$f" "$MESH/run.out"
done
