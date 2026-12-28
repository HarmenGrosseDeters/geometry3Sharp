#!/bin/bash
# Tets without a wrap, old against new code on 4, 2 and 1 cores (#2964 comment 8161388691). Usage: run-speed.sh <old dll> <new dll> <list> <shard> <shards> <out>
# A model is fetched here, used and deleted. Old and new take turns, a warm-up and one timed run each. Over 120 s on 4 cores with the old code: 4 cores only
set -u
OLD=$1; NEW=$2; LIST=$3; SHARD=$4; SHARDS=$5; OUT=$6; DIR=$(mktemp -d) || exit 1; trap 'rm -rf "${DIR:?}"' EXIT
# (two cores of their own, not the two threads of one)
TWO=0,1; [ "$(lscpu | awk -F: '/Thread\(s\) per core/ {gsub(/ /,"",$2); print $2}')" = 2 ] && TWO=0,2
n=0
arm() { local dll=$OLD; [ "$1" = new ] && dll=$NEW; NAME=$1 timeout 1500 taskset -c "$2" dotnet "$dll" "$f" 1 2> "$DIR/err" | tee -a "$OUT" | tee "$DIR/last"; [ "${PIPESTATUS[0]}" = 0 ] || echo "$id $1 on $2 EXIT $(head -n 1 "$DIR/err" | cut -c1-200 | sed "s#$DIR##g")" | tee -a "$OUT"; }
one() {
  id=$1; f="$DIR/$1.stl"; n=$((n + 1)); local a=old b=new
  curl -fsSL --retry 4 --retry-delay 20 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" < /dev/null || { echo "$id MISSING" | tee -a "$OUT"; return; }
  [ $((n % 2)) = 0 ] && { a=new; b=old; }
  arm $a 0-3; [ $a = old ] && cp "$DIR/last" "$DIR/first"; grep -q InputNotSupported "$DIR/last" && { rm -f "$f"; return; }
  arm $b 0-3; [ $b = old ] && cp "$DIR/last" "$DIR/first"
  if awk '{for (i = 1; i < NF; ++i) if ($i == "total") exit !($(i + 1) < 120)}' "$DIR/first"; then for c in $TWO 0; do arm $a $c; arm $b $c; done; else echo "$id over 120 s: 4 cores only" | tee -a "$OUT"; fi
  rm -f "$f"
}
one 74500
while read -r i; do one "$i"; done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$LIST")
echo "shard $SHARD done" | tee -a "$OUT"
