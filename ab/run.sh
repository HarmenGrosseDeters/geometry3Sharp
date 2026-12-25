#!/bin/bash
# ARMS: name:sha ...; IDS; ROUNDS; every repair in a process of its own, the arms in turn, the order reversed every round
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd); T="${RUNNER_TEMP:-/tmp}/abl"; mkdir -p "$T/models"; export AVALONIA_TELEMETRY_OPTOUT=1 DOTNET_CLI_TELEMETRY_OPTOUT=1
names=()
for a in $ARMS; do
  n=${a%%:*}; sha=${a#*:}; names+=("$n")
  git -C "$ROOT" worktree add -q --detach "$T/lib_$n" "$sha" || exit 1
  echo "arm $n = $(git -C "$T/lib_$n" rev-parse HEAD)"
  dotnet build "$T/lib_$n/geometry3Sharp_netstandard.csproj" -c Release -f net10.0 --nologo -v q 2>&1 | grep " error "
  mkdir -p "$T/h_$n"; cp "$ROOT"/ab/AbLarge.* "$T/h_$n/"
  dotnet build "$T/h_$n/AbLarge.csproj" -c Release -o "$T/out_$n" -p:G3DLL="$T/lib_$n/bin/Release/net10.0/geometry3Sharp.dll" --nologo -v q 2>&1 | grep " error "
  [ -f "$T/out_$n/AbLarge.dll" ] || { echo "arm $n not built"; exit 1; }
done
for id in $IDS; do
  f=""; for x in stl obj ply off; do curl -sfL -o "$T/models/$id.$x" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.$x" && { f="$T/models/$id.$x"; break; }; done
  [ -n "$f" ] || { echo "model $id: no download"; continue; }
  for ((k = 1; k <= ROUNDS; ++k)); do
    order=("${names[@]}"); if ((k % 2 == 0)); then order=(); for ((i = ${#names[@]} - 1; i >= 0; --i)); do order+=("${names[i]}"); done; fi
    for n in "${order[@]}"; do
      [ "$n" = sorted ] && export G3SORT=1 || export G3SORT=0
      out=$(timeout 1500 dotnet "$T/out_$n/AbLarge.dll" "$f" 2>&1); code=$?
      if [ $code -ne 0 ]; then echo "ROW $id round $k $n FAILED exit $code $(echo "$out" | grep -oE "OutOfMemory[A-Za-z]*|Out of memory" | head -1)"; else echo "ROW $id round $k $n $out"; fi
    done
  done
  rm -f "$f"
done
