# Laptop: random A8 poses for a running `laser_diag.py --follow` (through the live page, http://127.0.0.1:8090 via
# ssh -L). Presses the page's camera buttons (2 / 10 deg) to reach each random target, holds HOLD s, and every
# CHECK-th stop presses 'find' (measure the laser dot error). Ends with 'home'. Targets stay inside the region where
# the laser can follow within the tested joint range (2026-12-06 real geometry, laser 6.7 deg left / 3.7 deg up).
#   python random_tour.py [N=10] [HOLD=4] [CHECK=3] [seed]
import random
import sys
import time
import urllib.request

BASE = "http://127.0.0.1:8090"
N = int(sys.argv[1]) if len(sys.argv) > 1 else 10
HOLD = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
CHECK = int(sys.argv[3]) if len(sys.argv) > 3 else 3
rng = random.Random(int(sys.argv[4]) if len(sys.argv) > 4 else None)


def get(path, t=5):
    return urllib.request.urlopen(BASE + path, timeout=t).read().decode("utf-8")


def right_lim(tilt):          # pan right limit grows with tilt (laser roll +35 tested); left -20 everywhere
    return 8 if tilt < 30 else 12 if tilt < 35 else 16 if tilt < 40 else 20


def ok(p, t):
    return 26 <= t <= 44 and -20 <= p <= right_lim(t)


def presses(axis, d):
    neg, pos = ("CL", "CR") if axis == "p" else ("CU", "CD")
    key = pos if d > 0 else neg
    d = abs(d)
    return [key + "2"] * (d // 10) + [key + "1"] * ((d % 10) // 2)


def press_all(keys):
    for k in keys:
        get(f"/cmd?k={k}")
        time.sleep(0.15)


cur = (0, 30)
print(get("/cmd?k=home"), flush=True)
time.sleep(3)
errs = []
for i in range(1, N + 1):
    while True:
        tgt = (rng.randrange(-20, 21, 2), rng.randrange(26, 45, 2))
        if ok(*tgt) and abs(tgt[0] - cur[0]) + abs(tgt[1] - cur[1]) >= 8:
            break
    dp, dt = tgt[0] - cur[0], tgt[1] - cur[1]
    # keep every in-between pose inside the region: going up (tighter limit) -> pan first, going down -> tilt first
    keys = presses("p", dp) + presses("t", dt) if dt < 0 else presses("t", dt) + presses("p", dp)
    press_all(keys)
    cur = tgt
    time.sleep(HOLD)
    st = get("/status")
    print(f"{i:2d}. 카메라 목표 pan {tgt[0]:+3d} tilt {tgt[1]:2d} | {st}", flush=True)
    if CHECK and i % CHECK == 0:
        get("/cmd?k=find")
        t_end = time.time() + 45
        while time.time() < t_end:
            time.sleep(1.0)
            st = get("/status")
            if st.startswith("레이저 점") or "점 못 찾음" in st or "없음" in st:
                break
        print(f"    오차 재기 → {st}", flush=True)
        errs.append(st)
print(get("/cmd?k=home"), flush=True)
print(f"끝: 랜덤 자세 {N}개, 오차 재기 {len(errs)}번", flush=True)
