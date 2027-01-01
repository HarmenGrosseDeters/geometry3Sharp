#!/bin/bash
# run.sh A|B cores : THROWAWAY (#4727 speed measurement). Expects /tmp/b/{prof,plain,new,xatlas_driver} and G3.
set -e
H=$G3/benchmarks/UVProfile
cores=$2; set_=$(seq -s, 0 $((cores-1)))
python3 $H/canary.py
(cd /tmp && G3=$G3 python3 $H/fetch.py $(cat $H/shard$1.txt))
M="/tmp/m/in/cube.obj /tmp/m/in/plate.obj"; for m in $(cat $H/shard$1.txt); do M="$M /tmp/m/in/$m.obj"; done
O=/tmp/out; mkdir -p $O
serial=0; [ $cores = 1 ] && serial=1
arm() { # name dir env...
  local name=$1 dir=$2; shift 2
  echo "== $name"
  env UVS=$serial "$@" taskset -c $set_ dotnet /tmp/b/$dir/UVProfile.dll 3 $O/rows.jsonl $name $M
}
arm plain plain
arm prof prof UVP=1
if [ $cores = 4 ]; then
  arm servergc plain DOTNET_gcServer=1
  arm early prof UVT_EARLYINV=1
  arm ahead2 prof UVP=1 UVT_AHEAD2=1
  arm prof-again prof UVP=1
fi
# xatlas in-process time (ComputeCharts + PackCharts), input scaled to area ~1000 as in the concept runs
python3 $H/xatlas.py $cores $O/rows.jsonl /tmp/m/in/cube.obj $M
