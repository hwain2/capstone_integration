# aim_check.py signs, but wait until the BGC really reports angles before the first command.
# Reason (2026-12-07): opening the BGC port (CH9102, ttyACM0) seems to reboot the 8-bit board; right after open the
# readback is exactly 0.00/0.00 and the first CONTROL command was not followed. aim_check.start_bgc only waits for
# "any" readback, so it commanded during the board's start-up.
# Run from ~/rover_tracking:  python3 -B /tmp/signs_wait.py [extra aim_check args]
# ★ moves the lidar gimbal (same steps as aim_check.py signs --move --step-wait). Changes no file.
import os, sys, time
sys.path.insert(0, os.getcwd())
import aim_check as A
import lidar_hw as lh

_orig_start = A.start_bgc


def start_bgc(a, att):
    t_open = time.time()
    g = _orig_start(a, att)
    print("BGC 시작 대기: 되읽기 각도가 0.00/0.00 이 아니게 될 때까지 (최대 20 s, 모터 명령 안 보냄)", flush=True)
    last, h = None, None
    while time.time() - t_open < 20.0:
        h = g.horizon()
        if h is not None:
            v = (round(h[0], 2), round(h[1], 2))
            if v != last:
                print(f"  {time.time() - t_open:5.2f} s  되읽기 롤 {h[0]:+6.2f}  피치 {h[1]:6.2f}", flush=True)
                last = v
            if h[0] != 0.0 or h[1] != 0.0:
                break
        time.sleep(0.05)
    else:
        A.close_bgc(g)
        sys.exit("20 s 동안 되읽기가 0.00/0.00 그대로 → 중단 (자세 명령 안 보냄). 짐벌 12 V·보드 상태 확인")
    print(f"되읽기 시작까지 {time.time() - t_open:.2f} s. 1 s 더 기다린 뒤 모터 켜기 명령을 다시 보내고 시작", flush=True)
    time.sleep(1.0)
    with g.lock:
        g.ser.write(lh.bgc_frame(A.CMD_MOTORS_ON))
    time.sleep(0.5)
    return g


A.start_bgc = start_bgc
A.main(["signs", "--move", "--step-wait"] + sys.argv[1:])
