#!/bin/bash
# run_row.sh <row> <out.jsonl>: one web_random_order.csv row, both variants on this machine. Meshes are deleted afterwards.
row=$1; out=$2
dll=$(dirname "$0")/bin/Release/net10.0/uvfb-measure.dll
line=$(python3 -I -c "import csv,sys; r=list(csv.DictReader(open('demos/PrintPrep/data/web_random_order.csv')))[int(sys.argv[1])]; print(r['file_id'], r['path'])" "$row")
set -- $line
glb=/tmp/uvfb/$(printf %04d $row)_$1.glb
mkdir -p /tmp/uvfb
curl -sL --max-time 300 -o "$glb" "https://huggingface.co/datasets/allenai/objaverse/resolve/main/$2" || true
first=$(timeout 600 dotnet "$dll" "$glb" 0 2>/dev/null | tail -1)
if [ -z "$first" ]; then first="{\"row\":$row,\"variant\":0,\"status\":\"time_limit_or_crash\"}"; fi
echo "$first" | sed "s/^{/{\"row\":$row,/" >> "$out"
if echo "$first" | grep -q '"p1_runs":1'; then
  second=$(timeout 600 dotnet "$dll" "$glb" 1 2>/dev/null | tail -1)
  if [ -z "$second" ]; then second="{\"row\":$row,\"variant\":1,\"status\":\"time_limit_or_crash\"}"; fi
  echo "$second" | sed "s/^{/{\"row\":$row,/" >> "$out"
fi
rm -f "$glb"
