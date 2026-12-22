#!/bin/sh
# Builds the judge against the library of each arm: run_arms.sh <dir outside the repository> "name=ref[+resolve],..."  Prints the --arm arguments to <dir>/args
set -eu
out="$1"; root=$(git rev-parse --show-toplevel)
mkdir -p "$out"; : > "$out/args"; : > "$out/refs.txt"
for spec in $(echo "$2" | tr ',' ' '); do
    name=${spec%%=*}; ref=${spec#*=}; resolve=""
    case "$ref" in *+resolve) ref=${ref%+resolve}; resolve=" --resolve-open $name";; esac
    case "$name$ref" in *[!A-Za-z0-9_./-]*) echo "bad arm: $spec" >&2; exit 1;; esac
    git -C "$root" fetch -q origin "$ref"
    git -C "$root" worktree add -q --detach "$out/src-$name" FETCH_HEAD
    echo "arm $name = $(git -C "$out/src-$name" rev-parse HEAD)$resolve" >> "$out/refs.txt"
    dotnet build "$root/benchmarks/HollowThingi/HollowThingi.csproj" -c Release --no-incremental -p:G3Root="$out/src-$name/" -o "$out/bin-$name" -v q
    printf -- ' --arm %s=%s%s' "$name" "$out/bin-$name/HollowThingi.dll" "$resolve" >> "$out/args"
done
cat "$out/refs.txt"
