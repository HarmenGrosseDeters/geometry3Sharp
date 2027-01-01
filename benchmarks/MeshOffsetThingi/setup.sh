#!/bin/bash
# Builds the PR's library (new), master 6a4cfd03's (old: this tree with the PR's change to mesh_generators taken out) and one with a planted fault (bad), and the probe against each.
set -e
AB=$1; ROOT=$(git -C "$(dirname "$0")" rev-parse --show-toplevel); H=$ROOT/benchmarks/MeshOffsetThingi
mkdir -p "$AB"
for L in new old bad; do
  mkdir "$AB/src_$L"; git -C "$ROOT" archive HEAD | tar -x -C "$AB/src_$L"
  cd "$AB/src_$L"; git init -q .
  if [ $L = old ]; then
    git apply -R "$H/pr4831.diff"; git add mesh_generators
    [ "$(git write-tree --prefix=mesh_generators/)" = "$(cat "$H/old_tree.txt")" ] && echo "old sources are master's"
  fi
  [ $L = bad ] && sed -i 's/double eps = 1e-9 \* cellSize;/double eps = 1e-2 * cellSize;/' mesh_generators/DualContouring.ParallelSurface.cs
  dotnet build geometry3Sharp_netstandard.csproj -c Release -f net10.0 -p:RunAnalyzers=false -o "$AB/lib_$L" > "$AB/b.log" 2>&1 || { tail -5 "$AB/b.log"; exit 1; }
  dotnet build "$H/probe/probe.csproj" -c Release -p:AB="$AB" -p:Lib=lib_$L -o "$AB/p_$L" > "$AB/b.log" 2>&1 || { tail -5 "$AB/b.log"; exit 1; }
  cmp "$AB/lib_$L/geometry3Sharp.dll" "$AB/p_$L/geometry3Sharp.dll"
done
echo "sha256 $(sha256sum "$AB"/p_*/geometry3Sharp.dll | cut -c1-16 | tr '\n' ' ')"
