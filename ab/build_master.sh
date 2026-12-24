#!/bin/bash
# measurement only: a copy of this tree with the library changes taken out again
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd); T="${TMPDIR:-/tmp}"; T="${T%/}/ab_master"
mkdir -p "$T"; tar -C "$ROOT" --exclude=./.git --exclude=bin --exclude=obj --exclude=./tests -cf - . | tar -C "$T" -xf -
(cd "$T" && patch -p1 -R -s < ab/four.patch && ! grep -rq "WindingDecisionsOff" spatial mesh_ops)
AB_INNER=1 dotnet build "$T/demos/PrintPrep/src/PrintPrep.Cli/PrintPrep.Cli.csproj" -c Release --nologo -v q
