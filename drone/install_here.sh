#!/bin/bash
# 젯슨에서 실행: 이 폴더(~/lidar_pkg) 내용을 ~/rover_tracking 에 넣고 lidar_setup.sh 실행
src="$(cd "$(dirname "$0")" && pwd)"
dst=~/rover_tracking
[ -f "$dst/follow_rover_v2.py" ] || { echo "[실패] $dst 에 로버 추적 코드가 없음 (rover_tracking_only 먼저 설치)"; exit 1; }
[ -f "$dst/roi_scan.py" ] || { echo "[실패] $dst/roi_scan.py 없음"; exit 1; }
bk="$dst/_backup_$(date +%Y%m%d_%H%M%S)"
for f in "$src"/*.py "$src"/*.sh; do
  b=$(basename "$f"); [ "$b" = install_here.sh ] && continue
  [ -f "$dst/$b" ] && ! cmp -s "$f" "$dst/$b" && { mkdir -p "$bk"; cp "$dst/$b" "$bk/"; }
  cp "$f" "$dst/"
done
chmod +x "$dst"/*.sh
[ -d "$bk" ] && echo "기존 파일 백업: $bk"
echo "복사 끝 → $dst"
bash "$dst/lidar_setup.sh"
