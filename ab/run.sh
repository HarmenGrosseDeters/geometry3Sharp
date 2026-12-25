#!/bin/bash
# the path of the repair demo app without its window, on scans of 0.8 to 5.7 million triangles: once timed, once with a sampling profile. Measurement only, not for merging
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd); T="${RUNNER_TEMP:-/tmp}/app"; mkdir -p "$T/models"; export DOTNET_CLI_TELEMETRY_OPTOUT=1
sudo fallocate -l 10G /mnt/more.swap && sudo chmod 600 /mnt/more.swap && sudo mkswap -q /mnt/more.swap && sudo swapon /mnt/more.swap; free -g
echo "library $(git -C "$ROOT" rev-parse HEAD)"
cp -r "$ROOT/ab" "$T/src"; mv "$T/src/ap.cs.txt" "$T/src/ap.cs"; cd "$T"      # (outside the repository: its build settings do not apply)
dotnet build "$T/src/ap.csproj" -c Release -o "$T/out" -p:WT="$ROOT" --nologo -v q 2>&1 | grep " error "
(cd "$T" && dotnet tool install --tool-path "$T/tools" dotnet-trace > /dev/null) || exit 1
export DOTNET_ROOT=${DOTNET_ROOT:-/usr/share/dotnet} DOTNET_ROLL_FORWARD=Major
[ -f "$T/out/ap.dll" ] || { echo "not built"; exit 1; }
for id in $IDS; do
  f=""; for x in stl obj ply off; do curl -sfL -o "$T/models/$id.$x" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.$x" && { f="$T/models/$id.$x"; break; }; done
  [ -n "$f" ] || { echo "model $id: no download"; continue; }
  echo "=== $id, timed"; /usr/bin/time -f "major page faults %F" timeout 1200 dotnet "$T/out/ap.dll" "$f"
  echo "=== $id, profiled"
  timeout 1800 "$T/tools/dotnet-trace" collect --profile dotnet-sampled-thread-time --format Speedscope -o "$T/$id.nettrace" -- dotnet "$T/out/ap.dll" "$f" > "$T/$id.log" 2>&1; tail -3 "$T/$id.log"
  ls -la "$T"/$id.*
  python3 -I "$ROOT/ab/incl.py" "$T/$id.speedscope.json" | tr ';' '\n' | head -260
  python3 -I "$ROOT/ab/tree.py" "$T/$id.speedscope.json" 1 RunCore 22 | cut -c1-150 | head -400
  rm -f "$f" "$T"/$id.*
done
