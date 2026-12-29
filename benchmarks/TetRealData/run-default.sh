#!/bin/bash
# The built switch (#4466): MeshTetrahedralization with its defaults, and the wrap alone. Usage: run-default.sh <known | fresh> <shard> <shards> <out file> [most models]
# known: "id bits tets" of the last run: the tets of the mesher without a wrap must have the same bits; where it refused ("wrap"), the wrap must give as many tets as then (0: refused too)
# A model is fetched here, used and deleted. One process at a time, a method counts as failed above 900 s
set -u
KIND=$1; SHARD=$2; SHARDS=$3; OUT=$4; MOST=${5:-100000}; HERE=$(cd "$(dirname "$0")" && pwd); DLL="$HERE/bin/Release/net10.0/TetRealData.dll"
LIST="$HERE/samples/$KIND-3.txt"; [ -f "$LIST" ] && [ -f "$DLL" ] || { echo "no sample $KIND, or not built"; exit 2; }
DIR=$(mktemp -d) || exit 1; trap 'rm -rf "${DIR:?}"' EXIT
say() { cut -c1-900 | tee -a "$OUT"; }
one() {
  local id=$1 f="$DIR/$1.stl" arm rc
  curl -fsSL --retry 4 --retry-delay 20 -m 600 -o "$f" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$id.stl" < /dev/null || { echo "$id | - | MISSING" | say; return; }
  if [ "$KIND" = known ] || [ "$id" = 218730 ]; then
    echo "$id | expected | $2 $3" | say
    timeout 3600 dotnet "$DLL" judge default "$f" 2> "$DIR/err" < /dev/null | say; rc=${PIPESTATUS[0]}; [ "$rc" = 0 ] || echo "$id | default | EXIT $rc" | say
  else
    for arm in default wrap; do
      timeout 3600 dotnet "$DLL" judge $arm "$f" -more -sides 2> "$DIR/err" < /dev/null | say; rc=${PIPESTATUS[0]}
      [ "$rc" = 0 ] || echo "$id | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | say
    done
  fi
  rm -f "$f"
}
one 218730 DA99F21DFF80 4827
while read -r id bits tets; do one "$id" "${bits:-}" "${tets:-}"; done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$LIST" | head -n "$MOST")
echo "shard $SHARD of $KIND done" | say
