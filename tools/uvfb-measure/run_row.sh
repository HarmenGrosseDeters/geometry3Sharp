#!/bin/bash
# run_row.sh <row> <out.jsonl>: one row, plain defaults, variant 0 only. Classifies the row and deletes the mesh.
row=$1; out=$2
dll=$(dirname "$0")/bin/Release/net10.0/uvfb-measure.dll
line=$(python3 -I -c "import csv,sys; r=list(csv.DictReader(open('demos/PrintPrep/data/web_random_order.csv')))[int(sys.argv[1])]; print(r['file_id'], r['path'])" "$row")
set -- $line
glb=/tmp/uvfb/$(printf %04d $row)_$1.glb
mkdir -p /tmp/uvfb
curl -sL --max-time 300 -o "$glb" "https://huggingface.co/datasets/allenai/objaverse/resolve/main/$2" || true
if [ ! -s "$glb" ]; then echo "{\"row\":$row,\"class\":\"download_failed\"}" >> "$out"; exit 0; fi
start=$(date +%s)
timeout 600 /usr/bin/time -f "MAXRSS_KB=%M" -o /tmp/uvfb/time.txt dotnet "$dll" "$glb" 0 > /tmp/uvfb/out.txt 2> /tmp/uvfb/err.txt
rc=$?
secs=$(( $(date +%s) - start ))
rss=$(sed -n 's/MAXRSS_KB=//p' /tmp/uvfb/time.txt | tail -1)
# error text without paths: keep the last line, strip anything that looks like a path
msg=$(grep -v MAXRSS /tmp/uvfb/err.txt | tail -1 | sed -e 's#/[^ ]*##g' | cut -c1-200)
if [ $rc -eq 124 ]; then cls=slow_time_limit
elif [ $rc -eq 137 ] || grep -q "OutOfMemory" /tmp/uvfb/err.txt; then cls=out_of_memory
elif [ $rc -ne 0 ]; then cls=crash
else cls=ok; fi
json=$(tail -1 /tmp/uvfb/out.txt)
if [ "$cls" = ok ] && echo "$json" | grep -q '"status":"ReadFailed"'; then cls=bad_file; fi
printf '{"row":%s,"class":"%s","exit":%s,"secs":%s,"maxrss_kb":"%s","error":%s,"result":%s}\n' \
  "$row" "$cls" "$rc" "$secs" "$rss" "$(python3 -I -c 'import json,sys;print(json.dumps(sys.argv[1]))' "$msg")" "${json:-null}" >> "$out"
rm -f "$glb"
