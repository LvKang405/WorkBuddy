#!/bin/bash
# 分段并发下载 Ubuntu 20.04 rootfs
URL="https://cloud-images.ubuntu.com/releases/focal/release/ubuntu-20.04-server-cloudimg-amd64-root.tar.xz"
TOTAL=402636132
PARTS=8
SIZE=$((TOTAL / PARTS))
DIR="/c/Users/Administrator/WorkBuddy/2026-12-21-20-34-26/parts"
OUT="/c/Users/Administrator/WorkBuddy/2026-12-21-20-34-26/ubuntu-20.04-rootfs.tar.xz"
mkdir -p "$DIR"
rm -f "$DIR"/part* "$OUT"

echo "Starting $PARTS parallel downloads..."
for i in $(seq 0 $((PARTS-1))); do
  START=$((i * SIZE))
  if [ $i -eq $((PARTS-1)) ]; then
    END=$((TOTAL-1))
  else
    END=$(((i+1)*SIZE-1))
  fi
  curl.exe -sL --retry 3 -H "Range: bytes=$START-$END" -o "$DIR/part$i" "$URL" &
done
wait

echo "Merging parts..."
cat "$DIR"/part0 "$DIR"/part1 "$DIR"/part2 "$DIR"/part3 "$DIR"/part4 "$DIR"/part5 "$DIR"/part6 "$DIR"/part7 > "$OUT"
ls -lh "$OUT"
echo "Expected size: $TOTAL"
echo "Actual size:   $(stat -c %s "$OUT")"
