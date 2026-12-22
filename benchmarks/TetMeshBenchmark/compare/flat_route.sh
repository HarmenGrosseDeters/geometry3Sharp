#!/usr/bin/env bash
# #3297: flat_route.sh <stl> <id> <out dir> <work dir> <TetCdtReference.dll> <TetMeshBenchmark.dll>. One model: flat faces recut, exact mesher, point insertion up to
# p1 >= 5; if that is missed, once more with needle triangles of the surface split. Both attempts together stay in 540 s (mesher) and 900 s (insertion).
# final.csv: the row that counts (the retry only if it reaches p1 >= 5); attempts.csv: both rows with their seconds. Numbers only.
f=$1; id=$2; out=$3; w=$4; ref=$5; tb=$6
cdt_left=540; imp_left=900
attempt() { # <name> [refine ratio]
  local name=$1; rm -f "$w/$id.tets"; row=""; local s=$(date +%s.%N)
  if [ -n "${2:-}" ]; then export G3_REFINE=$2; else unset G3_REFINE; fi
  local c; c=$(G3_FLIP=1e-6 G3_EXPORT="$w/$id.tets" G3_DEADLINE_S=$cdt_left timeout -k 30 $((cdt_left + 30)) dotnet "$ref" mesh "$f" "$id" 400 20000 2>"$w/err" | grep "^$id,")
  local a=$(echo "$(date +%s.%N) - $s" | bc) b=0; grep "^flips," "$w/err" | sed "s/^/$name,/" >> "$out/flips.csv"
  echo "$name,$c" >> "$out/cdt.csv"
  if [ -s "$w/$id.tets" ] && [ "$imp_left" -gt 0 ]; then
    s=$(date +%s.%N)
    row=$(G3_INSERT=1 G3_STOP=5 timeout -k 5 "$imp_left" dotnet "$tb" tetfile "$w/$id.tets" "$f" "$id" 2>"$w/err" | grep "^$id," | tail -n 1)
    b=$(echo "$(date +%s.%N) - $s" | bc); grep -E "^(census|bad),$id," "$w/err" | sed "s/^/$name,/" >> "$out/census.csv"
    row=${row:-$id,CDT,0,NO_ROW}
  else row="$id,CDT,0,NO_EXPORT"; fi
  cdt_left=$(python3 -I -c "print(max(0, int($cdt_left - $a)))"); imp_left=$(python3 -I -c "print(max(0, int($imp_left - $b)))")
  echo "$name,$a,$b,$row" >> "$out/attempts.csv"; rm -f "$w/$id.tets"
}
ok() { python3 -I -c "import sys; r = sys.argv[1].split(','); sys.exit(0 if len(r) > 14 and r[3] == 'Done' and float(r[14]) >= 5 else 1)" "$1"; }
attempt first; best=$row
if ! ok "$row" && [ "$cdt_left" -gt 5 ]; then attempt retry 4; if ok "$row"; then best=$row; fi; fi
echo "$best" | tee -a "$out/final.csv"
