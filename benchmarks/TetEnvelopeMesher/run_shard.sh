#!/bin/bash
# One shard of the run on fresh models (#2964). Usage: run_shard.sh <known | pilot | full | trace> <shard> <shards> <TetEnvelopeMesher dll> <out file>
# known: the 20 models of gate 3 and of the review of PR 4016 (the method was changed after them, so they are no fresh test); pilot: the first 5 ids of fresh100.txt; full: the other 95.
# Always with the canary 218730 in shard 0. One process at a time, all arms of a model on the same machine.
# A model is fetched at run time and deleted after use. 900 s for the method and the judge together; the line "computed" tells which of them was cut off.
set -u
MODE=$1; SHARD=$2; SHARDS=$3; DLL=$4; OUT=$5; DIR=$(mktemp -d)
LIST="$(dirname "$0")/fresh100.txt"
KNOWN="83852 1772294 92417 852089 195682 94662 126286 65587 264707 39880 95418 69932 99911 734962 557384 1036464 886948 120756 40986 117682"
# trace: a hash after every step of 83852, on several machines: where do their results part
if [ "$MODE" = trace ]; then
  curl -fsSL --retry 4 -m 600 -o "$DIR/83852.stl" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/83852.stl"
  timeout 600 dotnet "$DLL" mesh "$DIR/83852.stl" -v -bits | cut -c1-300 | tee -a "$OUT"; rm -rf "$DIR"; exit 0
fi
FRESH="$(dirname "$0")/fresh100b.txt"
# xnew, xnewpilot: 100 models nobody has looked at (fresh100b.txt): the check, then its cost
# xagain: the same models, what refusing does with the status and the judge's line of every result
# xrefuse: the known and the fresh models: the cheaper distance, and what refusing costs
# xtime: the time of the default once more on the second hundred, every setting twice in turn (the first run gave +19.3 % there, the limit of the registration is 19 %)
[ "${MODE:0:5}" = xtime ] && export REFUSE_DEFAULT_ONLY=1
case "$MODE" in xtime) IDS="$(tr '\n' ' ' < "$FRESH")";; xtime1) IDS="$(tr '\n' ' ' < "$LIST")";; xrefuse | xagain) IDS="$(cat "$LIST" <(echo) "$FRESH" | tr '\n' ' ')";; xnewpilot) IDS="$(head -n 5 "$FRESH" | tr '\n' ' ')";; xnew) IDS="$(tail -n +6 "$FRESH" | tr '\n' ' ')";; xpilot) IDS="$(head -n 5 "$LIST" | tr '\n' ' ')";; xfull | xcost) IDS="$(tail -n +6 "$LIST" | tr '\n' ' ')";; known) IDS="$KNOWN";; pilot) IDS="$(head -n 5 "$LIST" | tr '\n' ' ')";; full) IDS="$(tail -n +6 "$LIST" | tr '\n' ' ')";; *) echo "unknown mode"; exit 2;; esac
[ "$SHARD" = 0 ] && IDS="$IDS 218730"
k=0
for id in $IDS; do
  i=$k; k=$((k + 1)); [ "$id" != 218730 ] && [ $((i % SHARDS)) -ne "$SHARD" ] && continue
  [ "$id" = 218730 ] && [ "$SHARD" != 0 ] && continue
  f="$DIR/$id.stl"; curl -fsSL --retry 4 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" || { echo "$id | - | MISSING" | tee -a "$OUT"; continue; }
  # xpilot, xfull: the check for inputs that cross themselves (registration 8078836532)
  if [ "$MODE" = xnew ] || [ "$MODE" = xnewpilot ]; then
    for what in crossing crossing-cost; do
      timeout 1500 dotnet "$DLL" $what "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
      [ "$rc" -eq 0 ] || echo "$id | $what | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
    done
    rm -f "$f"; continue
  fi
  if [ "${MODE:0:1}" = x ]; then
    timeout 3000 dotnet "$DLL" $(case "$MODE" in xcost) echo crossing-cost;; xrefuse | xtime | xtime1) echo refuse;; xagain) echo refuse-all;; *) echo crossing;; esac) "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$id | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
    rm -f "$f"; continue
  fi
  for arm in envelope finished tolerance default; do
    timeout 900 dotnet "$DLL" judge $arm "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$id | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
  done
  rm -f "$f"
done
rm -rf "$DIR"
