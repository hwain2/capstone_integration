"""
PC 모의 시험 (장비 없이) — aim_check.py 의 laser / aim / scan 을 가짜 장치로 끝까지 돌린다. 2026-12-06

  python mock_test.py              # 전체 (약 2~3 분, 실시간으로 돌기 때문)
  python mock_test.py nominal      # 시나리오 하나만: nominal / roll_flip / k_error

가짜 장치
  FakeBgc    : BGC 짐벌. 명령 → 120°/s 로 따라감, 되읽기 20 ms 늦음. roll_flip=True 면 '실물'은 반대로 돌지만
               되읽기는 lidar_hw 부호를 거쳐 명령과 같은 값으로 나옴 (실제로 부호가 틀렸을 때와 같음)
  FakeA8     : A8 (pan/tilt 고정)
  FakeCamera : A8 영상. '실물' 레이저 빔이 바닥에 닿은 점을 '실물' 카메라(K_true)로 찍어 빨간 점을 그림. 가만히 있는 빨간 물체도 하나 둠
  TF03       : twin_tf03.VirtualTF03. 'readback' = 코드가 믿는 빔 (현장 --virtual-tf03 과 같음), 'physical' = 실물 빔 (진짜 라이다 흉내)
시나리오
  nominal   : 전부 맞음 → laser·aim·scan 모두 PASS 여야 함
  roll_flip : ROLL_SIGN 이 틀림 → laser 는 FAIL(거울), aim(가상 readback)은 PASS 로 속음, aim/scan(physical)은 FAIL
  k_error   : 실제 렌즈 fx·fy 가 설정보다 10 % 큼 → laser 가 '각도에 비례' 오차로 잡아야 함
"""
import io
import math
import os
import sys
import threading
import time
from collections import deque
from contextlib import redirect_stdout

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "ref"))                                   # roi_scan.py (젯슨 rover_tracking 사본)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "lidar_jetson1_v2", "jetson"))

import numpy as np                                                                # noqa: E402

import aim_check as ac                                                            # noqa: E402
import roi_scan as rs                                                             # noqa: E402
import twin_tf03                                                                  # noqa: E402

W, H = 1920, 1080
K_CFG = np.array([[1124.0, 0, 960.0], [0, 1124.0, 540.0], [0, 0, 1]])
CAM_H, PAN, TILT = 1.10, 0.0, 30.0                 # 책상 위 기체, A8 30° 아래


class FakeBgc:
    def __init__(self, att, roll_flip=False, speed=120.0, delay=0.02, start=(0.0, 45.0)):
        self.att, self.roll_flip, self.speed, self.delay = att, roll_flip, speed, delay
        self.lock = threading.Lock()
        self.cmd = list(start)
        self.phys = list(start)                    # 실물 수평기준 (롤, 피치) [deg] (우리 부호)
        self.t = time.time()
        self.hist = deque(maxlen=400)
        self._guess = (0.0, 45.0)

    def _upd(self):
        now = time.time()
        step = self.speed * (now - self.t)
        for i in range(2):
            e = self.cmd[i] - self.phys[i]
            self.phys[i] += max(-step, min(step, e))
        self.t = now
        self.hist.append((now, self.phys[0], self.phys[1]))
        return now

    def command(self, ph, th):
        with self.lock:
            self._upd()
            self.cmd = [-ph if self.roll_flip else ph, th]

    def horizon(self):
        with self.lock:
            now = self._upd()
            a = np.array(self.hist)
            t = now - self.delay
            ph, th = float(np.interp(t, a[:, 0], a[:, 1])), float(np.interp(t, a[:, 0], a[:, 2]))
        return (-ph if self.roll_flip else ph), th, t        # 되읽기는 lidar_hw 부호를 거쳐 '명령과 같은 부호'로 보임

    def joints(self):
        h = self.horizon()
        jr, jp = rs.joints_for_horizon(h[0], h[1], self.att[0], self.att[1], guess=self._guess)
        self._guess = (jr, jp)
        return jr, jp, h[2]

    def true_beam(self, pose):
        with self.lock:
            self._upd()
            ph, th = self.phys
        jr, jp = rs.joints_for_horizon(ph, th, self.att[0], self.att[1])
        o = ac.lidar_pos(pose)
        return o, rs.R_wb(*pose[1:]) @ rs.beam_body(jr, jp)

    def close(self):
        pass


class FakeA8:
    def __init__(self, pan, tilt):
        self.pan, self.tilt = pan, tilt

    def set_mode(self, m):
        pass

    def start_attitude_stream(self, hz):
        pass

    def set_angles(self, p, t):
        self.pan, self.tilt = p, t
        return p, t

    def request_attitude(self):
        pass

    def angles(self, max_age=0.5):
        return self.pan, self.tilt

    def angles_at(self, t):
        return self.pan, self.tilt

    def close(self):
        pass


class FakeCamera:
    def __init__(self, bgc, a8, pose, K_true, scene):
        self.bgc, self.a8, self.pose, self.K, self.scene = bgc, a8, pose, K_true, scene
        rng = np.random.default_rng(1)
        bg = rng.integers(70, 140, (H, W, 1), dtype=np.uint8).repeat(3, axis=2)
        bg[300:380, 1500:1600] = (40, 40, 200)                                 # 가만히 있는 빨간 물체
        self.bg = bg
        self.cam = ac.cam_pos(pose)

    def read(self, timeout=1.0):
        time.sleep(1 / 30)
        f = self.bg.copy()
        o, b = self.bgc.true_beam(self.pose)
        r = self.scene.hit(o, b)
        if r is not None:
            px = ac.project_px(o + b * r, self.K, self.a8.pan, self.a8.tilt, self.pose[3], self.cam)
            if px is not None and 0 <= px[0] < W and 0 <= px[1] < H:
                u, v = px
                y0, y1, x0, x1 = int(max(0, v - 14)), int(min(H, v + 15)), int(max(0, u - 14)), int(min(W, u + 15))
                yy, xx = np.mgrid[y0:y1, x0:x1]
                d2 = (xx - u) ** 2 + (yy - v) ** 2
                patch = f[y0:y1, x0:x1].astype(np.float32)
                halo = np.exp(-d2 / (2 * 7.0 ** 2))[..., None]
                patch = patch * (1 - halo) + halo * np.array([30, 30, 255], np.float32)
                core = (d2 <= 9)[..., None]
                patch = np.where(core, 255.0, patch)                          # 가운데 포화 (하얗게)
                f[y0:y1, x0:x1] = patch.astype(np.uint8)
        return True, f

    def release(self):
        pass


def install(roll_flip=False, k_scale=1.0, tf="readback"):
    """aim_check 의 장치 함수들을 가짜로 바꿔 끼움"""
    pose = ac.ground_pose(ac.build_parser().parse_args(["aim", "--cam-h", str(CAM_H)]))
    att = (pose[1], pose[2], 0.0)
    bgc = FakeBgc(att, roll_flip=roll_flip)
    a8 = FakeA8(PAN, TILT)
    K_true = K_CFG.copy()
    K_true[0, 0] *= k_scale
    K_true[1, 1] *= k_scale
    ac.load_calib = lambda path: (K_CFG.copy(), np.zeros(5), (W, H))
    ac.open_a8 = lambda a: a8
    ac.open_bgc = lambda port, att_fn, speed_dps=60.0: bgc
    ac.open_frames = lambda a: FakeCamera(bgc, a8, pose, K_true, twin_tf03.Scene())
    real_open_tf03 = ac._real_open_tf03
    if tf == "physical":
        ac.open_tf03 = lambda a, g, p, scene: twin_tf03.VirtualTF03(scene, lambda t=None: p, beam_fn=lambda t: bgc.true_beam(p))
    else:
        ac.open_tf03 = real_open_tf03
    return bgc


ac._real_open_tf03 = ac.open_tf03


def run(name, argv, check, **kw):
    install(**kw)
    buf = io.StringIO()
    t0 = time.time()
    try:
        with redirect_stdout(buf):
            res = ac.main(argv + ["--bgc-port", "FAKE"])
        ok, why = check(res)
    except SystemExit as e:
        ok, why, res = False, f"sys.exit: {e}", None
    except Exception as e:                                       # noqa: BLE001
        import traceback
        ok, why, res = False, "예외: " + "".join(traceback.format_exception_only(type(e), e)).strip(), None
        buf.write(traceback.format_exc())
    print(f"\n----- {name}  ({time.time() - t0:.1f} s) -----")
    print(buf.getvalue().rstrip())
    print(f">>> {'OK ' if ok else 'BAD'} {why}")
    return ok


def laser_args():
    return ["laser", "--cam-h", str(CAM_H), "--points", "9", "--frac", "0.3", "--frame-wait", "0.3", "--move"]


def aim_args(extra=()):
    return ["aim", "--cam-h", str(CAM_H), "--move", "--virtual-tf03", "--sec", "0.5"] + list(extra)


def scan_args():
    return ["scan", "--cam-h", str(CAM_H), "--move", "--virtual-tf03", "--cone", "3.0", "0.3"]


GRID = ["--grid", "7", "--step", "1.0", "--dist", "1.6", "--target-r", "0.05"]   # 바닥(2.2 m) 앞 1.6 m 에 지름 10 cm 판


def grid_off(r):
    g = r.get("grid")
    if not g or g["dx"] is None:
        return None
    return math.hypot(g["dx"], g["dy"])


def has(msgs, word):
    return any(word in m for m in msgs)


SCEN = {
    "nominal": [
        ("laser 9점", laser_args(), lambda r: (r["ok"], "laser PASS 기대"), {}),
        ("aim 가상(readback)", aim_args(), lambda r: (r["ok"], "PASS 기대"), {}),
        ("aim physical + grid", aim_args(GRID),
         lambda r: (r["ok"] and grid_off(r) is not None and grid_off(r) < 1.0, "PASS, 지도 중심 ±1° 기대"),
         dict(tf="physical")),
        ("scan physical (가상 라바콘)", scan_args(), lambda r: (r.get("ok") and r.get("err_ne", 9) < 0.3, "라바콘 0.3 m 안 기대"),
         dict(tf="physical")),
    ],
    "roll_flip": [
        ("laser 9점", laser_args(), lambda r: (not r["ok"] and has(r["msgs"], "거울"), "FAIL + '거울' 판정 기대"), dict(roll_flip=True)),
        ("aim 가상(readback)", aim_args(), lambda r: (r["ok"], "가상 TF03 은 PASS 로 속아야 정상 (사각지대 확인)"), dict(roll_flip=True)),
        ("aim physical + grid", aim_args(GRID),
         lambda r: (not r["ok"] or grid_off(r) is None or grid_off(r) > 1.0, "FAIL 또는 좌우 어긋남 기대"),
         dict(roll_flip=True, tf="physical")),
        ("scan physical (가상 라바콘)", scan_args(), lambda r: (not r.get("ok") or r.get("err_ne", 0) > 0.3, "실패 또는 위치 틀림 기대"),
         dict(roll_flip=True, tf="physical")),
    ],
    "k_error": [
        ("laser 9점", laser_args(), lambda r: (not r["ok"] and has(r["msgs"], "비례"), "FAIL + '비례' 판정 기대"), dict(k_scale=1.10)),
    ],
}


def main():
    names = sys.argv[1:] or list(SCEN)
    results = []
    for sc in names:
        print(f"\n================ 시나리오: {sc} ================")
        for name, argv, check, kw in SCEN[sc]:
            results.append((sc, name, run(f"{sc} / {name}", argv, check, **kw)))
    print("\n================ 요약 ================")
    for sc, name, ok in results:
        print(f"{'OK ' if ok else 'BAD'}  {sc:10s} {name}")
    bad = sum(1 for *_, ok in results if not ok)
    print(f"\n{len(results) - bad}/{len(results)} 기대대로")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
