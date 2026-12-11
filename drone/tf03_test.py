"""
TF03 거리 읽기 시험 (비행 코드와 같은 lidar_hw.TF03Serial 사용, 모터 안 움직임)

  python3 tf03_test.py                     # lidar_ports.conf 의 TF03 포트, 10 초
  python3 tf03_test.py /dev/ttyUSB0 --sec 20
판정: 측정 주기 80 Hz 이상(연속 스윕은 100 Hz 전제), 유효 비율, 거리가 실제(줄자)와 맞는지 눈으로 확인.
"""
import argparse, os, sys, time

from lidar_hw import TF03Serial


def conf(key):
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "lidar_ports.conf")
    if os.path.exists(p):
        for line in open(p):
            if line.startswith(key + "="):
                return line.strip().split("=", 1)[1] or None
    return None


ap = argparse.ArgumentParser()
ap.add_argument("port", nargs="?")
ap.add_argument("--sec", type=float, default=10.0)
a = ap.parse_args()
port = a.port or conf("TF03")
if not port:
    sys.exit("TF03 포트 모름 → python3 lidar_find_ports.py 먼저, 또는 포트를 직접 지정")
print("TF03:", port)
tf = TF03Serial(port)
t0 = time.time(); last_print = t0; n = ok = 0; t_prev = t0
try:
    while time.time() - t0 < a.sec:
        time.sleep(0.5)
        now = time.time()
        s = tf.samples_between(t_prev, now); t_prev = now
        n += len(s); ok += sum(1 for _, r, _ in s if r is not None)
        rs = [r for _, r, _ in s if r is not None]
        print(f"{now - t0:5.1f}s  {len(s) / 0.5:6.1f} Hz  유효 {len(rs)}/{len(s)}  거리 {rs[-1] if rs else '-'} m")
finally:
    tf.close()
el = time.time() - t0
hz = n / el
print(f"\n평균 {hz:.1f} Hz, 유효 {ok}/{n}")
if n == 0:
    print("FAIL: 데이터 없음 (포트·보율 115200·출력 형식 확인)"); sys.exit(1)
print("PASS" if hz >= 80 and ok > 0 else "확인 필요: 주기가 낮거나 유효값 없음 (벽을 향해 다시)")
