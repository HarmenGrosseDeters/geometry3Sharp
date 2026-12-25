#!/bin/bash
# One shard of the run on fresh models (#2964). Usage: run_shard.sh <pilot | full> <shard> <shards> <TetEnvelopeMesher dll> <out file>
# pilot: the canary 218730 and the first 5 ids of fresh100.txt; full: the other 95, and the canary in shard 0. One process at a time, both arms of a model on the same machine.
# A model is fetched at run time and deleted after use. 600 s for the method (a longer one counts as cut off), 900 s with the judge.
set -u
MODE=$1; SHARD=$2; SHARDS=$3; DLL=$4; OUT=$5; DIR=$(mktemp -d)
LIST="$(dirname "$0")/fresh100.txt"
if [ "$MODE" = pilot ]; then IDS="218730 $(head -n 5 "$LIST" | tr '\n' ' ')"; else IDS="$(tail -n +6 "$LIST" | tr '\n' ' ')"; fi
[ "$MODE" = full ] && [ "$SHARD" = 0 ] && IDS="$IDS 218730"
k=0
for id in $IDS; do
  i=$k; k=$((k + 1)); [ "$id" != 218730 ] && [ $((i % SHARDS)) -ne "$SHARD" ] && continue
  [ "$id" = 218730 ] && [ "$SHARD" != 0 ] && continue
  f="$DIR/$id.stl"; curl -fsSL --retry 4 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" || { echo "$id | - | MISSING" | tee -a "$OUT"; continue; }
  for arm in envelope default; do
    timeout 900 dotnet "$DLL" judge $arm "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$id | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
  done
  rm -f "$f"
done
rm -rf "$DIR"
