#!/bin/bash
# ARMS: name:sha ...; the oriented copy of every model by both versions, then the whole repair by both for the models whose copies differ
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd); T="${RUNNER_TEMP:-/tmp}/op"; mkdir -p "$T/m"; export DOTNET_CLI_TELEMETRY_OPTOUT=1
names=()
for a in $ARMS; do
  n=${a%%:*}; sha=${a#*:}; names+=("$n")
  git -C "$ROOT" worktree add -q --detach "$T/lib_$n" "$sha" || exit 1
  echo "arm $n = $(git -C "$T/lib_$n" rev-parse HEAD)"
  dotnet build "$T/lib_$n/geometry3Sharp_netstandard.csproj" -c Release -f net10.0 --nologo -v q 2>&1 | grep " error "
  mkdir -p "$T/h_$n"; cp "$ROOT"/ab/OpenParts.* "$T/h_$n/"
  dotnet build "$T/h_$n/OpenParts.csproj" -c Release -o "$T/out_$n" -p:G3DLL="$T/lib_$n/bin/Release/net10.0/geometry3Sharp.dll" --nologo -v q 2>&1 | grep " error "
  [ -f "$T/out_$n/OpenParts.dll" ] || { echo "arm $n not built"; exit 1; }
done
get() { for x in stl obj ply off; do curl -sfL --retry 5 --retry-delay 20 -o "$T/m/$1.$x" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$1.$x" && return; rm -f "$T/m/$1.$x"; done; echo "model $1: no download"; }
export -f get; export T
xargs -P 6 -I{} bash -c 'get {}' < "$ROOT/ab/thingi.txt"
echo "thingi files $(ls "$T/m" | wc -l)"
if [ "$WEB" -gt 0 ]; then
  python3 "$ROOT/benchmarks/MeshRepairBenchmark/fetch_objaverse.py" --count "$WEB" --seed 3930 | tail -2
  mv "$ROOT"/benchmarks/MeshRepairBenchmark/data/objaverse/meshes/*.glb "$T/m/"
fi
touch "$T/m/canary.stl"
echo "files $(ls "$T/m" | wc -l)"
for n in "${names[@]}"; do
  (COPYONLY=1 timeout 5400 dotnet "$T/out_$n/OpenParts.dll" "$T"/m/* > "$T/copy_$n.txt" 2>&1; echo "copy pass $n exit $?") &
done; wait
for n in "${names[@]}"; do echo "$n rows $(grep -c ' copy ' "$T/copy_$n.txt") failed $(grep -c FAILED "$T/copy_$n.txt") copy seconds $(grep -o 'copyS [0-9.]*' "$T/copy_$n.txt" | awk '{s+=$2} END {print s}')"; done
# (how many have two or more parts, an open part, an open part that looks inside out: thingi ids are numbers, web ids are not)
awk '/ copy /{w=($2~/^[0-9]+$/)?"thingi":"web"; n[w]++; if($6>1&&$8>0)a[w]++; if($6>1&&$10>0)b[w]++} END{for(w in n)print "set",w,n[w],"several parts with an open one",a[w]+0,"with an open one that looks inside out",b[w]+0}' "$T/copy_new.txt"
join -j 1 <(awk '/ copy /{print $2,$12}' "$T/copy_old.txt" | sort) <(awk '/ copy /{print $2,$12}' "$T/copy_new.txt" | sort) | awk '$2!=$3{print $1}' > "$T/diff.txt"
echo "copies that differ: $(wc -l < "$T/diff.txt")"
# (the old version's repairs of the models in repaired_before.txt are known from run 51804965350, bit for bit the same each time: only the controls are repeated with it)
{ cat "$T/diff.txt" "$ROOT/ab/repaired_before.txt"; echo 1004827; echo canary; } | sort -u > "$T/todo.txt"
while read -r id; do
  for n in "${names[@]}"; do
    [ "$n" = old ] && grep -qx "$id" "$ROOT/ab/repaired_before.txt" && continue
    timeout 900 dotnet "$T/out_$n/OpenParts.dll" "$T"/m/$id.* 2>&1 | sed "s/^/ROW $n /" || echo "ROW $n $id stopped"
  done
done < "$T/todo.txt"
# the same reading, several parts, one of them open, at most 200,000 triangles: the hollow check can still differ. A random sample, both versions
awk '/ copy /&&$6>1&&$8>0&&$4<=200000{print $2}' "$T/copy_new.txt" | sort -u | comm -23 - "$T/todo.txt" | shuf -n "$SAME" --random-source=<(yes 3930) > "$T/same.txt"
echo "same reading, sampled: $(wc -l < "$T/same.txt")"
while read -r id; do for n in "${names[@]}"; do timeout 600 dotnet "$T/out_$n/OpenParts.dll" "$T"/m/$id.* 2>&1 | sed "s/^/SAME $n /" || echo "SAME $n $id stopped"; done; done < "$T/same.txt"
