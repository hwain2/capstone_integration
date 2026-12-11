# ★ Moves the lidar gimbal. Careful step test on the Jetson after the 2.40b8 upgrade (2026-12-07).
#   cd ~/rover_tracking && python3 -B /tmp/bgc_safe_steps.py [--hold 3]
# Uses lidar_hw.py (our signs: roll beam right +, pitch down +). Steps pitch down 10/20/30/45/60, then roll ±15 at 45,
# then back to level. Each step must be reached (|err| < 2 deg for 0.3 s) within 4 s and must not oscillate
# (no back-and-forth swing > 1.5 deg near the target, > 4.5 deg on the way, over 0.8 s windows).
# Otherwise: command the last good pose, release, exit.
# Does not send MOTORS_ON (2.40b8 turns motors on by itself after its start-up gyro calibration). Changes no file.
import argparse
import os
import struct
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.getcwd())
import lidar_hw as lh

STEPS = [(0.0, 0.0), (0.0, 10.0), (0.0, 20.0), (0.0, 30.0), (0.0, 45.0), (0.0, 60.0),
         (0.0, 45.0), (15.0, 45.0), (-15.0, 45.0), (0.0, 45.0), (0.0, 20.0), (0.0, 0.0)]
STEPS90 = [(0.0, 0.0), (0.0, 30.0), (0.0, 45.0), (0.0, 60.0), (0.0, 70.0), (0.0, 80.0), (0.0, 90.0),
           (0.0, 60.0), (0.0, 30.0), (0.0, 0.0)]          # --to90: is aim_check's PARK (straight down) reachable?
STEPS_ROLL = [(0.0, 0.0), (0.0, 30.0), (10.0, 30.0), (20.0, 30.0), (30.0, 30.0), (35.0, 30.0), (0.0, 30.0),
              (-10.0, 30.0), (-20.0, 30.0), (-30.0, 30.0), (-40.0, 30.0), (0.0, 30.0), (0.0, 0.0)]
# --roll-range: aim_check laser (cam-h 1.0, A8 tilt 30, 9 points) needs joint roll -39..+31 at pitch 22..42
DESC = {(0.0, 70.0): "빔 70° 아래", (0.0, 80.0): "빔 80° 아래", (0.0, 90.0): "빔 바로 아래 (aim_check PARK)",
        (0.0, 10.0): "빔 10° 아래", (0.0, 20.0): "빔 20° 아래", (0.0, 30.0): "빔 30° 아래", (0.0, 45.0): "빔 45° 아래",
        (0.0, 60.0): "빔 60° 아래", (15.0, 45.0): "빔이 기체 오른쪽으로", (-15.0, 45.0): "빔이 기체 왼쪽으로",
        (0.0, 0.0): "수평"}
for _r in (10.0, 20.0, 30.0, 35.0, 40.0):
    DESC[(_r, 30.0)] = f"30° 아래에서 빔이 오른쪽으로 {_r:.0f}°"
    DESC[(-_r, 30.0)] = f"30° 아래에서 빔이 왼쪽으로 {_r:.0f}°"
TOL, STABLE_S, REACH_S, OSC_DEG = 2.0, 0.3, 4.0, 1.5


def resid(win, k, h=0.5):
    """wobble of column k of win [(t, roll, pitch)]: biggest back-and-forth swing [deg] if the readback turned around
    at least twice (hysteresis h); 0 for a plain move, a stop, or a single overshoot"""
    ys = [x[k] for x in win]
    tp, dirn, ext = [ys[0]], 0, ys[0]
    for y in ys[1:]:
        if dirn == 0:
            if abs(y - tp[-1]) > h:
                dirn, ext = (1 if y > tp[-1] else -1), y
        elif (y - ext) * dirn > 0:
            ext = y
        elif abs(y - ext) > h:
            tp.append(ext)
            dirn, ext = -dirn, y
    tp.append(ext)
    if len(tp) - 2 < 2:
        return 0.0
    # only swings between two turn-arounds (not the leg in from the window start, which may be the move itself)
    return max(abs(tp[i + 1] - tp[i]) for i in range(1, len(tp) - 2))


def open_gimbal(port, speed_dps):
    import serial
    g = lh.BgcLidarGimbal.__new__(lh.BgcLidarGimbal)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.02
    s.dtr = False
    s.rts = False
    s.open()
    g.ser, g.att_fn, g.speed = s, (lambda: (0.0, 0.0, 0.0)), speed_dps
    g.lock = threading.Lock()
    g.h = None
    g._guess = (0.0, 45.0)
    g.stop = False
    threading.Thread(target=g._poll, args=(50,), daemon=True).start()
    return g


def release(g):
    with g.lock:
        g.ser.write(lh.bgc_frame(lh.CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0)))


def conf_port():
    try:
        for line in open("lidar_ports.conf"):
            if line.startswith("BGC="):
                return line.split("=", 1)[1].strip()
    except OSError:
        pass
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--hold", type=float, default=3.0, help="seconds to stay at each reached step (to look)")
    ap.add_argument("--speed", type=float, default=30.0)
    ap.add_argument("--to90", action="store_true", help="pitch steps down to 90 (straight down) instead of the default set")
    ap.add_argument("--roll-range", action="store_true", help="at pitch 30, roll out to +35 and -40 (laser test range)")
    ap.add_argument("--poses", help='own steps "roll,pitch roll,pitch ..." (level is added at start and end); |roll|<=40, 0<=pitch<=90')
    a = ap.parse_args()
    steps = STEPS_ROLL if a.roll_range else (STEPS90 if a.to90 else STEPS)
    if a.poses:
        own = [tuple(float(x) for x in p.split(",")) for p in a.poses.split()]
        if any(len(p) != 2 or abs(p[0]) > 40.0 or not 0.0 <= p[1] <= 90.0 for p in own):
            sys.exit("--poses: 롤 ±40, 피치 0~90 안의 'roll,pitch' 만")
        steps = [(0.0, 0.0)] + own + [(0.0, 0.0)]
    port = a.port or conf_port()
    if not port:
        sys.exit("BGC 포트 모름 (lidar_ports.conf)")
    print(f"lidar_hw: ROLL_SIGN {lh.ROLL_SIGN:+.0f}, PITCH_SIGN {lh.PITCH_SIGN:+.0f}; port {port}; speed {a.speed} deg/s", flush=True)
    g = open_gimbal(port, a.speed)
    t0 = time.time()
    hist = deque()
    try:
        # 1) wait for the board's start-up: readback present and not exactly 0/0, then steady for 1.5 s
        print("시작 대기 (명령 안 보냄)...", flush=True)
        steady_since = None
        while True:
            if time.time() - t0 > 25.0:
                sys.exit("25 s 안에 되읽기가 안정되지 않음 → 중단 (명령 안 보냄)")
            h = g.horizon()
            time.sleep(0.02)
            if h is None or (h[0] == 0.0 and h[1] == 0.0):
                continue
            hist.append((time.time(), h[0], h[1]))
            while hist and hist[0][0] < time.time() - 1.0:
                hist.popleft()
            spread = max(max(x[1] for x in hist) - min(x[1] for x in hist), max(x[2] for x in hist) - min(x[2] for x in hist))
            if spread < 1.0:
                steady_since = steady_since or time.time()
                if time.time() - steady_since > 1.5:
                    break
            else:
                steady_since = None
        h = g.horizon()
        print(f"{time.time() - t0:5.1f} s 시작: 되읽기 롤 {h[0]:+6.2f}  피치(아래+) {h[1]:+6.2f}", flush=True)

        last_good = None
        for tgt in steps:
            g.command(*tgt)
            ts = time.time()
            win = deque()
            in_since = reached = ts_hold = None
            held = []                     # readback while holding a reached step
            osc = 0.0                     # worst wobble seen: back-and-forth swing over the last 0.8 s
            shake = False
            while True:
                now = time.time()
                if reached is None and now - ts > REACH_S:
                    break                                        # did not get there in time
                if reached is not None and now - ts_hold >= a.hold:
                    break                                        # looked at it long enough
                time.sleep(0.02)
                h = g.horizon()
                if h is None:
                    continue
                now = time.time()
                win.append((now, h[0], h[1]))
                while win and win[0][0] < now - 0.8:
                    win.popleft()
                steep = abs(tgt[1]) >= 80.0                      # near straight down the roll angle is ill-defined
                near = (steep or abs(h[0] - tgt[0]) < TOL) and abs(h[1] - tgt[1]) < TOL
                if len(win) >= 10:
                    w = resid(win, 2) if steep else max(resid(win, 1), resid(win, 2))
                    if near:
                        osc = max(osc, w)
                        if w > OSC_DEG:
                            shake = True
                            break                                # wobbling around the target
                    elif w > 3.0 * OSC_DEG:
                        osc = max(osc, w)
                        shake = True
                        break                                    # shaking hard on the way
                if near:
                    in_since = in_since or now
                    if reached is None and now - in_since >= STABLE_S:
                        reached, ts_hold = in_since - ts, now
                else:
                    in_since = None
                if reached is not None:
                    held.append((h[0], h[1]))
            h = g.horizon()
            ok = reached is not None and not shake
            hs = ""
            if len(held) >= 5:
                rr, pp = [x[0] for x in held], [x[1] for x in held]
                hs = f" | 유지 중 폭 롤 {max(rr) - min(rr):.2f}° 피치 {max(pp) - min(pp):.2f}° ({len(held)}개)"
            print(f"명령 롤 {tgt[0]:+5.1f} 피치 {tgt[1]:5.1f} | 되읽기 롤 {h[0]:+6.2f} 피치 {h[1]:+6.2f} | "
                  f"{'도달 %.1f s' % reached if reached is not None else '★ 도달 못함'} | 흔들림 {osc:.2f}°{hs} | 기대: {DESC.get(tgt, '')}",
                  flush=True)
            if not ok:
                back = last_good or (0.0, 0.0)
                print(f"★ 중단: {'떨림' if shake else '목표에 못 감'} → 마지막 정상 자세 {back} 로 되돌림", flush=True)
                g.command(*back)
                time.sleep(3.0)
                h = g.horizon()
                print(f"  되돌린 뒤 되읽기 롤 {h[0]:+6.2f} 피치 {h[1]:+6.2f}", flush=True)
                return 2
            last_good = tgt
        print("모든 단계 통과", flush=True)
        return 0
    finally:
        try:
            release(g)
            time.sleep(0.1)
        finally:
            g.stop = True
            time.sleep(0.05)
            g.ser.close()


if __name__ == "__main__":
    sys.exit(main())
