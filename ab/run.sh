#!/bin/bash
# the path of the repair demo app without its window, on scans of 0.8 to 5.7 million triangles: two versions of the library in turn, then a profile of the new one. Measurement only, not for merging
set -uo pipefail
BASE=10ffec14537950a096820846a13f5813fc6b4e19
ROOT=$(cd "$(dirname "$0")/.." && pwd); T="${RUNNER_TEMP:-/tmp}/app"; mkdir -p "$T/models"; export DOTNET_CLI_TELEMETRY_OPTOUT=1
sudo fallocate -l 10G /mnt/more.swap && sudo chmod 600 /mnt/more.swap && sudo mkswap -q /mnt/more.swap && sudo swapon /mnt/more.swap; free -g
git -C "$ROOT" worktree add -q --detach "$T/base" "$BASE" || exit 1
for v in old new; do
  W="$ROOT"; [ $v = old ] && W="$T/base"
  echo "$v: library $(git -C "$W" rev-parse HEAD)"
  mkdir -p "$T/src_$v"; cp "$ROOT/ab/ap.csproj" "$T/src_$v/"; cp "$ROOT/ab/ap.cs.txt" "$T/src_$v/ap.cs"      # (outside the repository: its build settings do not apply)
  (cd "$T" && dotnet build "$T/src_$v/ap.csproj" -c Release -o "$T/out_$v" -p:WT="$W" --nologo -v q 2>&1 | grep " error ")
  [ -f "$T/out_$v/ap.dll" ] || { echo "not built"; exit 1; }
done
(cd "$T" && dotnet tool install --tool-path "$T/tools" dotnet-trace > /dev/null) || exit 1
export DOTNET_ROOT=${DOTNET_ROOT:-/usr/share/dotnet} DOTNET_ROLL_FORWARD=Major
for id in $IDS; do
  f=""; for x in stl obj ply off; do curl -sfL -o "$T/models/$id.$x" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.$x" && { f="$T/models/$id.$x"; break; }; done
  [ -n "$f" ] || { echo "model $id: no download"; continue; }
  for v in old new new old; do
    echo "=== $id, $v"; /usr/bin/time -f "major page faults %F" timeout 1200 dotnet "$T/out_$v/ap.dll" "$f"
  done
  if [ "$id" = "$PROFILE" ]; then
    echo "=== $id, new, profiled"
    timeout 1800 "$T/tools/dotnet-trace" collect --profile dotnet-sampled-thread-time --format Speedscope -o "$T/$id.nettrace" -- dotnet "$T/out_new/ap.dll" "$f" > "$T/$id.log" 2>&1; tail -3 "$T/$id.log"
    python3 -I "$ROOT/ab/incl.py" "$T/$id.speedscope.json" | tr ';' '\n' | head -260
    python3 -I "$ROOT/ab/tree.py" "$T/$id.speedscope.json" 1 RunCore 22 | cut -c1-150 | head -400
  fi
  rm -f "$f" "$T"/$id.*
done
