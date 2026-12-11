#!/bin/bash
# 로버 추적 + 라바콘 인식 + 짐벌 LiDAR ROI 스캔 실행 (run_cone.sh 에 --lidar-scan 을 붙임)
#   ./run_lidar.sh test           FC 없이 (드론 모터 명령 안 보냄). ★ 라이다 짐벌 모터는 움직임
#   ./run_lidar.sh fly            FC 연결
#   추가 옵션은 run_cone.sh 와 같음 (--conn /dev/ttyACM0, --rover-link ..., --show)
cd "$(dirname "$0")"
[ -f run_cone.sh ] || { echo "run_cone.sh 없음 → yolo_jetson1 묶음(라바콘 YOLO) 먼저 설치"; exit 1; }
[ -f lidar_ports.conf ] || { echo "lidar_ports.conf 없음 → python3 lidar_find_ports.py 먼저"; exit 1; }
source lidar_ports.conf
[ -n "$BGC" ] && [ -n "$TF03" ] || { echo "lidar_ports.conf 에 BGC/TF03 빈 칸 → 장치 연결 후 python3 lidar_find_ports.py"; exit 1; }
mode="${1:-test}"; shift
exec ./run_cone.sh "$mode" --lidar-scan --bgc-port "$BGC" --tf03-port "$TF03" "$@"
