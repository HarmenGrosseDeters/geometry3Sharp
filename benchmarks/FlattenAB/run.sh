#!/usr/bin/env bash
# one model: A = base, B = PR, interleaved ABBA per thread count. usage: run.sh <model> <dir of base build> <dir of PR build>
set -u
model=$1; A=$2; B=$3
if [[ $model != canary-* ]]; then
  path=$(python3 -c "import csv,sys;r=list(csv.DictReader(open('demos/PrintPrep/data/web_random_order.csv')));print(r[int(sys.argv[1])]['path'])" "$model")
  dir=$(mktemp -d); file="$dir/$model.glb"
  curl -sSfL --retry 8 --retry-delay 20 --retry-all-errors -o "$file" \
    "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8/$path" || exit 1
  target=$file
else
  target=$model
fi
for t in $THREADS; do
  cpus=$([ "$t" = 1 ] && echo 0 || ([ "$t" = 2 ] && echo 0,1 || echo 0-3))
  for pair in $(seq 1 "$PAIRS"); do
    order=$([ $((pair % 2)) = 1 ] && echo "A B" || echo "B A")
    if [ -n "${ARMS:-}" ]; then order=$ARMS; fi
    for arm in $order; do
      dll=$([ $arm = A ] && echo "$A" || echo "$B")/FlattenAB.dll
      out=$(/usr/bin/time -f "rss_kb=%M" timeout "$RUN_TIMEOUT" taskset -c $cpus dotnet "$dll" "$target" "$WARM" "$RUNS" 2>&1); rc=$?
      echo "ROW model=$model var=${G3VAR:-0} threads=$t pair=$pair arm=$arm rc=$rc $(echo "$out" | grep -E 'RESULT|NOT REPEATABLE|Exception' | head -1 | sed 's/RESULT //') $(echo "$out" | grep rss_kb)"
    done
  done
done
