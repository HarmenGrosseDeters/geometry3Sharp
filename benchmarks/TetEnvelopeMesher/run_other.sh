#!/bin/bash
# One shard of the runs on closed web models and closed CAD exports (#2964, the test after `fourth`). Usage: run_other.sh <web | web-pilot | abc | abc-pilot | parts | parts-pilot> <shard> <shards> <TetEnvelopeMesher dll> <out file>
# web: Objaverse (CC BY and CC0 only), the committed random list benchmarks/RealDataModulesThingi/objaverse_all_shards.csv from row 4001 on (pilot: from row 3001 on). abc: a seeded sample of one chunk of
# the ABC dataset per shard. Each shard takes its files in order and stops after WANT closed ones; open files are only counted. Every method reads the same file, which InputFacts.cs wrote.
# parts: the FreeCAD parts library (CC BY 3.0) at a fixed commit, one file per family of parts (parts_library.py); the pilot takes the list from its end.
# Models are fetched here, used and deleted. Always with the canary 218730 in shard 0. One process at a time, all methods of a model on the same machine.
set -u
MODE=$1; SHARD=$2; SHARDS=$3; DLL=$4; OUT=$5; HERE=$(cd "$(dirname "$0")" && pwd); START=$(date +%s)
DIR=$(mktemp -d) || exit 1
CHUNKS="0026 0051 0093 0096"      # (four of 0001 to 0099 without 0007 and 0050, which earlier work used: random.Random(2026122704).sample)
case "$MODE" in web-known) WANT=1000;; web|web-new) WANT=17;; web-pilot) WANT=5;; parts) WANT=25;; parts-pilot) WANT=5;; abc) WANT=25;; abc-pilot) WANT=5;; *) echo "unknown mode"; exit 2;; esac
say() { cut -c1-900 | tee -a "$OUT"; }
methods() {     # <id> <file>
  local arm sides rc
  for arm in $(case "$MODE" in web-known) echo library;; web-new) echo library library-own finished;; *) echo library finished default;; esac); do
    sides=""; [ "$arm" != default ] && sides="-sides"
    timeout $([ -n "$sides" ] && echo 4500 || echo 900) dotnet "$DLL" judge $arm "$2" $sides 2> "$DIR/err" | say; rc=${PIPESTATUS[0]}
    [ "$rc" -eq 0 ] || echo "$1 | $arm | EXIT $rc $(head -c 300 "$DIR/err" | head -n 1 | sed "s#$DIR##g")" | say
  done
}
have=0
model() {     # <id> <file>: facts, then the methods if it is closed; false when the shard has enough
  local id=$1 file=$2 rc
  timeout 600 dotnet "$DLL" facts "$file" "$DIR/$id.g3mesh" "$id" 2> "$DIR/err" | say; rc=${PIPESTATUS[0]}
  [ "$rc" -eq 0 ] || echo "$id | facts | EXIT $rc" | say
  if [ "$rc" -eq 0 ] && [ -s "$DIR/$id.g3mesh" ]; then [ "$id" = 218730 ] || have=$((have + 1)); methods "$id" "$DIR/$id.g3mesh"; fi
  find "${DIR:?}" -maxdepth 1 -type f -name "$id.*" -delete
  if [ $(($(date +%s) - START)) -gt 16200 ]; then echo "shard $SHARD stops after 4.5 hours with $have closed ones" | say; return 1; fi
  [ "$have" -lt "$WANT" ]
}
if [ "$SHARD" = 0 ]; then curl -fsSL --retry 4 -m 600 -o "$DIR/218730.stl" "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/218730.stl" && model 218730 "$DIR/218730.stl"; fi
# web-known: the closed ones of the run 52159696252, again with the final form of the cure (#2964)
if [ "$MODE" = web-known ]; then
  while read -r uid; do
    part=$(grep "^$uid," "$HERE/../RealDataModulesThingi/objaverse_all_shards.csv" | cut -d, -f2)
    curl -fsSL --retry 4 --retry-delay 20 --max-filesize 300000000 -m 600 -o "$DIR/$uid.glb" "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8/glbs/$part/$uid.glb" < /dev/null || { echo "$uid | facts | MISSING" | say; continue; }
    model "$uid" "$DIR/$uid.glb" < /dev/null || break
  done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$HERE/web_known.txt")
elif [ "${MODE%-pilot}" = web ] || [ "$MODE" = web-new ]; then
  FIRST=4001; LAST=6000; [ "$MODE" = web-new ] && FIRST=5001; [ "$MODE" = web-pilot ] && { FIRST=3001; LAST=3060; }
  while IFS=, read -r uid part licence faces; do
    curl -fsSL --retry 4 --retry-delay 20 --max-filesize 300000000 -m 600 -o "$DIR/$uid.glb" "https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8/glbs/$part/$uid.glb" < /dev/null || { echo "$uid | facts | MISSING" | say; continue; }
    model "$uid" "$DIR/$uid.glb" < /dev/null || break
  done < <(tail -n +2 "$HERE/../RealDataModulesThingi/objaverse_all_shards.csv" | tr -d '\r' | sed -n "${FIRST},${LAST}p" | awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n')
elif [ "${MODE%-pilot}" = parts ]; then
  C="$DIR/library"; git init -q "$C" && git -C "$C" fetch -q --depth 1 https://github.com/FreeCAD/FreeCAD-library.git 398e28462638aa1ce4d234d187b169a271d557bf && git -C "$C" update-ref HEAD FETCH_HEAD || exit 1
  python3 -I "$HERE/parts_library.py" select "$C" "$DIR/chosen.txt" | say; [ "$MODE" = parts-pilot ] && { tac "$DIR/chosen.txt" > "$DIR/back.txt"; mv "$DIR/back.txt" "$DIR/chosen.txt"; }
  while IFS=$'\t' read -r id p; do
    git -C "$C" show "HEAD:$p" > "$DIR/$id.stl" < /dev/null || { echo "$id | facts | MISSING" | say; continue; }
    model "$id" "$DIR/$id.stl" < /dev/null || break
  done < <(awk -v s="$SHARD" -v n="$SHARDS" '(NR - 1) % n == s % n' "$DIR/chosen.txt")
else
  CHUNK=$(echo $CHUNKS | cut -d' ' -f$((SHARD % 4 + 1))); [ "$MODE" = abc-pilot ] && CHUNK=0000
  BOX=/mnt/abc; sudo mkdir -p $BOX && sudo chown "$USER" $BOX || exit 1
  curl -fsSL --retry 4 https://deep-geometry.github.io/abc-dataset/data/obj_v00.txt -o "$DIR/list.txt" || exit 1
  URL=$(tr -d '\r' < "$DIR/list.txt" | awk -v f="abc_${CHUNK}_obj_v00.7z" '$2==f {print $1}'); [ -n "$URL" ] || { echo "chunk $CHUNK is not in the list" | say; exit 1; }
  # (the server was down for days: a 503 ends the job at once)
  CODE=$(curl -sIL -m 60 -o /dev/null -w '%{http_code}' "$URL"); [ "$CODE" = 503 ] && { echo "chunk $CHUNK: the server answers 503" | say; exit 1; }
  # (a limit on the whole download: the server can ask for a wait of 6 hours, which curl obeys)
  timeout 1500 curl -fsSL --retry 6 --retry-delay 30 --retry-all-errors -C - -o $BOX/chunk.7z "$URL" || { echo "chunk $CHUNK: the download failed or took more than 25 min" | say; exit 1; }
  7z l -slt $BOX/chunk.7z > "$DIR/listing.txt" && python3 -I "$HERE/other_models.py" select "$DIR/listing.txt" "$DIR/chosen.txt" 70 || exit 1
  7z x -y $BOX/chunk.7z -o$BOX/x @"$DIR/chosen.sorted" > /dev/null || { echo "chunk $CHUNK: not unpacked" | say; exit 1; }
  echo "chunk $CHUNK, $(wc -l < "$DIR/chosen.txt") files chosen" | say
  while IFS= read -r p; do
    id=$(basename "$p" | cut -d_ -f1); mv "$BOX/x/$p" "$DIR/$id.obj" || { echo "$id | facts | MISSING" | say; continue; }
    model "$id" "$DIR/$id.obj" < /dev/null || break
  done < "$DIR/chosen.txt"
fi
echo "shard $SHARD: $have closed ones in $(($(date +%s) - START)) s" | say
