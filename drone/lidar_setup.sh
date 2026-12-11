#!/bin/bash
# 젯슨에서: 라이다 짐벌 코드 점검 + 포트 찾기 (모터 안 움직임)
cd "$(dirname "$0")"
source ~/venv/bin/activate 2>/dev/null
echo "젯슨: $(hostname) / 폴더: $(pwd)"
python3 -c 'import serial, numpy; print("OK  pyserial", serial.__version__, "| numpy", numpy.__version__)' || { echo "[실패] pyserial 없음 (pip 설치하지 말고 사용자에게 알릴 것)"; exit 1; }
python3 -c 'import roi_scan, lidar_hw; print("OK  roi_scan, lidar_hw import")' || exit 1
python3 follow_rover_v2.py --help | grep -q -- "--bgc-port" && echo "OK  follow_rover_v2.py --lidar-scan 옵션 있음" || { echo "[실패] follow_rover_v2.py 에 --lidar-scan 없음"; exit 1; }
id -nG | grep -qw dialout && echo "OK  dialout 그룹 (시리얼 권한)" || echo "[주의] dialout 그룹 아님 → 시리얼 열기 실패할 수 있음"
echo "--- USB 시리얼 장치"
ls -l /dev/serial/by-id/ 2>/dev/null || echo "(없음)"
echo "--- 포트 찾기"
python3 lidar_find_ports.py
rc=$?
[ -f lidar_ports.conf ] && { echo "--- lidar_ports.conf"; cat lidar_ports.conf; }
if [ $rc -eq 0 ]; then echo "점검 끝: BGC·TF03 둘 다 찾음"; else echo "점검 끝: 장치 일부 못 찾음 (연결 후 python3 lidar_find_ports.py 다시)"; fi
exit 0
