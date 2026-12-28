#!/bin/bash
# The three methods on one sample of real models, for evaluate.py. Usage: run.sh <sample> <shard> <shards> <out file> [most models]; samples: thingi, thingi-known, parts, web-1, web-2 (samples/*.txt)
# A model is fetched here, used and deleted. Always with the canary 218730 in shard 0. One process at a time, all methods of a model on the same machine. The method counts as failed above 900 s (evaluate.py).
set -u
SAMPLE=$1; SHARD=$2; SHARDS=$3; OUT=$4; MOST=${5:-100000}; HERE=$(cd "$(dirname "$0")" && pwd); DLL="$HERE/bin/Release/net10.0/TetRealData.dll"
[ -f "$HERE/samples/$SAMPLE.txt" ] || { echo "no sample $SAMPLE"; exit 2; }
[ -f "$DLL" ] || { echo "build it first: dotnet build $HERE -c Release"; exit 2; }
DIR=$(mktemp -d) || exit 1; trap 'rm -rf "${DIR:?}"' EXIT
say() { cut -c1-900 | tee -a "$OUT"; }
get() { curl -fsSL --retry 4 --retry-delay 20 --max-filesize 300000000 -m 600 -o "$1" "$2" < /dev/null; }
thingi() { get "$DIR/$1.stl" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/$1.stl"; }
judged() {     # <id> <file>
  local arm sides rc
  for arm in library finished default; do
    sides="-sides"; [ "$arm" = default ] && sides=""       # (the second check takes minutes on its hundreds of thousands of tets)
    timeout $([ -n "$sides" ] && echo 4500 || echo 900) dotnet "$DLL" judge $arm "$2" $sides 2> "$DIR/err" < /dev/null | say; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$1 | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | say
    [ "$arm" = library ] && grep -q "^$1 | library | starts, open" "$OUT" && break       # (the class refuses open inputs)
  done
}
converted() {     # <id> <file>: what the input is, and one file that every method then reads
  local rc
  timeout 600 dotnet "$DLL" facts "$2" "$DIR/$1.g3mesh" "$1" 2> "$DIR/err" < /dev/null | say; rc=${PIPESTATUS[0]}; [ "$rc" -eq 0 ] || echo "$1 | facts | EXIT $rc" | say
  [ -s "$DIR/$1.g3mesh" ] && judged "$1" "$DIR/$1.g3mesh"
}
if [ "$SHARD" = 0 ]; then if thingi 218730; then judged 218730 "$DIR/218730.stl"; else echo "218730 | - | MISSING" | say; fi; fi
if [ "$SAMPLE" = parts ]; then
  # (CC BY 3.0; the names of all files, the content of one when it is asked for)
  C="$DIR/library"; git init -q "$C" && git -C "$C" remote add origin https://github.com/FreeCAD/FreeCAD-library.git && git -C "$C" fetch -q --depth 1 --filter=blob:none origin 398e28462638aa1ce4d234d187b169a271d557bf && git -C "$C" update-ref HEAD FETCH_HEAD || exit 1
fi
while IFS=$'\t' read -r id path; do
  case "$SAMPLE" in
    thingi*) thingi "$id" && judged "$id" "$DIR/$id.stl";;
    parts) git -C "$C" show "HEAD:$path" > "$DIR/$id.stl" < /dev/null && converted "$id" "$DIR/$id.stl";;
    web*) part=$(grep "^$id," "$HERE/../RealDataModulesThingi/objaverse_all_shards.csv" | cut -d, -f2)
      get "$DIR/$id.glb" "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8/glbs/$part/$id.glb" && converted "$id" "$DIR/$id.glb";;
  esac
  grep -q "^$id | " "$OUT" || echo "$id | - | MISSING" | say
  find "${DIR:?}" -maxdepth 1 -type f -name "$id.*" -delete
done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$HERE/samples/$SAMPLE.txt" | head -n "$MOST")
