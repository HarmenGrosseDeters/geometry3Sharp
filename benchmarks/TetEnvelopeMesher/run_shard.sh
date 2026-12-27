#!/bin/bash
# One shard of the run on fresh models (#2964). Usage: run_shard.sh <known | cures | pilot | full | trace> <shard> <shards> <TetEnvelopeMesher dll> <out file>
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
# cures: the known models, the five for the cures of the simplification (registration 8081116887) and four slow ones for that of the improvement, with and without the latter
CURED="112530 331745 325076 325084 226679 77525 99029 288447 314748"
# new: 100 models that this method has never seen (fresh100b.txt; the check of PR 4135 is measured on them too), all in one run
FRESH="$(dirname "$0")/fresh100b.txt"
# third: 100 more that no arm has seen (fresh100c.txt, drawn with the seed 2026122602), the setting of registration 8092535797 against SurfaceTolerance with its second improvement
THIRD="$(dirname "$0")/fresh100c.txt"
# fourth: 240 more that no tet run has used (fresh240d.txt, drawn with the seed 2026122703): the class of the library, SurfaceTolerance with its second improvement and the default, the first two with both checks, the default with the judge. fourth-pilot: five models seen before, for the harness
FOURTH="$(dirname "$0")/fresh240d.txt"
# all: every model of the runs near and third, envelope-grow alone (to compare the bits of a changed prototype with those runs)
# library: every known model, the class of the library against this prototype, SurfaceTolerance and the default
# near: late rounds only near the bad tets (after registration 8092244466), with and without, sizes growing at once, on the 29 known models and those of the second run
# verdicts: every known model, only what the class and the default say (#4374), to be compared with the rows of the runs library and fourth
case "$MODE" in verdicts|moved) IDS="$KNOWN $CURED $(cat "$LIST" <(echo) "$FRESH" <(echo) "$THIRD" <(echo) "$FOURTH" | tr '\n' ' ')";; fourth) IDS="$(tr '\n' ' ' < "$FOURTH")";; fourth-pilot) IDS="126286 65587 627441 81262 1772294";; near) IDS="$KNOWN $CURED $(tr '\n' ' ' < "$FRESH")";; new) IDS="$(tr '\n' ' ' < "$FRESH")";; all) IDS="$KNOWN $CURED $(cat "$FRESH" <(echo) "$THIRD" | tr '\n' ' ')";; library) IDS="$KNOWN $CURED $(cat "$LIST" <(echo) "$FRESH" <(echo) "$THIRD" | tr '\n' ' ')";; third|sides) IDS="$(tr '\n' ' ' < "$THIRD")";; cures) IDS="$KNOWN $CURED";; xpilot) IDS="$(head -n 5 "$LIST" | tr '\n' ' ')";; xfull) IDS="$(tail -n +6 "$LIST" | tr '\n' ' ')";; known) IDS="$KNOWN";; pilot) IDS="$(head -n 5 "$LIST" | tr '\n' ' ')";; full) IDS="$(tail -n +6 "$LIST" | tr '\n' ' ')";; *) echo "unknown mode"; exit 2;; esac
[ "$SHARD" = 0 ] && IDS="$IDS 218730"
k=0
for id in $IDS; do
  i=$k; k=$((k + 1)); [ "$id" != 218730 ] && [ $((i % SHARDS)) -ne "$SHARD" ] && continue
  [ "$id" = 218730 ] && [ "$SHARD" != 0 ] && continue
  f="$DIR/$id.stl"; curl -fsSL --retry 4 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" || { echo "$id | - | MISSING" | tee -a "$OUT"; continue; }
  # xpilot, xfull: the check for inputs that cross themselves (registration 8078836532)
  if [ "${MODE:0:1}" = x ]; then
    timeout 1500 dotnet "$DLL" crossing "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$id | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
    rm -f "$f"; continue
  fi
  if [ "$MODE" = verdicts ] || [ "$MODE" = moved ]; then timeout 2700 dotnet "$DLL" $([ "$MODE" = moved ] && echo verdict-class || echo verdict) "$f" 2> "$DIR/err" | cut -c1-600 | tee -a "$OUT"; rc=${PIPESTATUS[0]}; [ "$rc" -eq 0 ] || echo "$id | - | EXIT $rc" | tee -a "$OUT"; rm -f "$f"; continue; fi
  # sides: the second check (SideCheck.cs) on the results of both methods for the 100 models of the run third
  if [ "$MODE" = sides ]; then
    for arm in envelope-grow finished; do timeout 2400 dotnet "$DLL" sides $arm "$f" 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}; [ "$rc" -eq 0 ] || echo "$id | $arm | EXIT $rc" | tee -a "$OUT"; done
    rm -f "$f"; continue
  fi
  ARMS="envelope finished tolerance default"; [ "$MODE" = cures ] && ARMS="envelope envelope-grow"; [ "$MODE" = new ] && ARMS="envelope finished envelope-grow"; [ "$MODE" = third ] && ARMS="envelope-grow finished"; [ "$MODE" = all ] && ARMS="envelope-grow"; [ "$MODE" = library ] && ARMS="library finished default"; [ "${MODE%-pilot}" = fourth ] && ARMS="library finished default"; [ "$MODE" = near ] && ARMS="envelope-grow envelope-both"
  # library: the prototype runs on the first sample only, the runs 52057625276 and 52059209824 have its bits for the other 229
  [ "$MODE" = library ] && grep -qx "$id" "$LIST" && ARMS="library envelope-grow finished default"
  for arm in $ARMS; do
    SIDES=""; [ "${MODE%-pilot}" = fourth ] && [ "$arm" != default ] && SIDES="-sides"       # (the default is in no bar, and the second check takes minutes on its hundreds of thousands of tets)
    timeout $([ -n "$SIDES" ] && echo 1800 || echo 900) dotnet "$DLL" judge $arm "$f" $SIDES 2> "$DIR/err" | tee -a "$OUT"; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$id | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | tee -a "$OUT"
    # library: it refuses open inputs, so the other methods are not timed on them
    [ "$arm" = library ] && grep -q "^$id | library | starts, open" "$OUT" && break
  done
  rm -f "$f"
done
rm -rf "$DIR"
