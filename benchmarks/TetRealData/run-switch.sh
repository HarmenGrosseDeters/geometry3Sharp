#!/bin/bash
# May the mesher without a wrap become the default (#4466)? The class, today's default and fTetWild on the same files. Usage: run-switch.sh <sample> <shard> <shards> <out file> [most models]
# A model is fetched here, used and deleted, so is what fTetWild made of it. One process at a time. Every method counts as failed above 900 s. fTetWild runs only with FTETWILD=1 (on GitHub runners)
set -u
SAMPLE=$1; SHARD=$2; SHARDS=$3; OUT=$4; MOST=${5:-100000}; HERE=$(cd "$(dirname "$0")" && pwd); DLL="$HERE/bin/Release/net10.0/TetRealData.dll"
[ -f "$HERE/samples/$SAMPLE.txt" ] && [ -f "$DLL" ] || { echo "no sample $SAMPLE, or not built"; exit 2; }
DIR=$(mktemp -d) || exit 1; trap 'rm -rf "${DIR:?}"' EXIT
say() { cut -c1-900 | tee -a "$OUT"; }
ended() { [ "$3" -eq 0 ] || echo "$1 | $2 | EXIT $3 $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | say; }
one() {
  local id=$1 f="$DIR/$1.stl" arm info
  curl -fsSL --retry 4 --retry-delay 20 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" < /dev/null || { echo "$id | - | MISSING" | say; return; }
  for arm in library default; do
    timeout 3600 dotnet "$DLL" judge $arm "$f" -more -sides 2> "$DIR/err" < /dev/null | say; ended "$id" $arm "${PIPESTATUS[0]}"
    # (an open input: both ways of the normal call take the wrap, nothing to compare)
    grep -q "^$id | library | starts, open" "$OUT" && { find "${DIR:?}" -maxdepth 1 -type f -name "$id.*" -delete; return; }
  done
  if [ "${FTETWILD:-0}" = 1 ]; then
    timeout 900 dotnet "$DLL" faces "$f" "$DIR/$id.faces" x 2> "$DIR/err" < /dev/null
    echo "$id | ftetwild | starts, closed" | say
    # (its last line of errors, as Python gives the cause there)
    (cd "$DIR" && timeout 960 python3 "$HERE/ftetwild.py" "$DIR/$id.faces" "$DIR/$id.tets" > "$DIR/info" 2> "$DIR/err" < /dev/null); rc=$?; info=$(tail -n 1 "$DIR/info")
    [ $rc -eq 0 ] || echo "$id | ftetwild | EXIT $rc $(grep -v '^ *$' "$DIR/err" | tail -n 1 | head -c 300 | sed "s#$DIR##g")" | say
    [ -s "$DIR/$id.tets" ] && [ -n "$info" ] && { timeout 3600 dotnet "$DLL" outside "$DIR/$id.tets" "$f" "$info" 2> "$DIR/err" < /dev/null | say; ended "$id" ftetwild "${PIPESTATUS[0]}"; }
  fi
  # (fTetWild leaves files of its own in the current folder)
  find "${DIR:?}" -maxdepth 1 -type f -delete
}
[ "$SHARD" = 0 ] && one 218730
while read -r id; do one "$id"; done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$HERE/samples/$SAMPLE.txt" | head -n "$MOST")
