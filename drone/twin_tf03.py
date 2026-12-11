"""
가상 TF03 (디지털트윈) — 2026-12-06
lidar_hw.TF03Serial 과 같은 인터페이스 (read_after, samples_between, close). 실물 라이다 없이 roi_scan / aim_check 를 끝까지 돌릴 때 쓴다.

  100 Hz 로 '빔'을 하나 만들고 가상 장면(지면 z = 0, 라바콘, 평면)과 처음 만나는 거리를 돌려준다.
  빔 = 기본은 실물 짐벌 되읽기: gimbal.joints() + gimbal.horizon() + pose_fn → roi_scan.beam_point 와 같은 계산.
       beam_fn(t) → (원점, 단위 방향) 을 주면 그것을 쓴다 (PC 모의 시험에서 '실제 물리 빔'을 넣을 때).

★ 한계: 빔 방향을 코드가 믿는 값(되읽기 + lidar_hw 의 SIGN + roi_scan 의 좌표 가정)으로 만들기 때문에
  롤·피치 부호, 장착 위치, 카메라 캘리브레이션이 틀려도 '맞았다'고 나온다. 그런 오차는 aim_check.py laser 로 확인.
  이것으로 확인되는 것: BGC 통신·도달 판정·스윕 추종 지연·스캔 순서·지면/라바콘 추정·코드가 끝까지 도는지.

좌표: roi_scan 과 같음 (world NED, 지면 z = 0, 기체 z = −높이).
"""
import math
import threading
import time
from collections import deque

import numpy as np

import roi_scan as rs


def ray_ground(o, b):
    return (-o[2]) / b[2] if b[2] > 1e-9 and o[2] < 0 else None


def ray_plane(o, b, n, d):
    den = float(n @ b)
    if abs(den) < 1e-9:
        return None
    t = (d - float(n @ o)) / den
    return t if t > 1e-6 else None


def ray_cone(o, b, c_ne, r0=rs.CONE_R0, h=rs.CONE_H):
    """지면에 선 원뿔 (바닥 반지름 r0, 높이 h, 중심 c_ne) 옆면과 처음 만나는 거리"""
    k = r0 / h
    ax, ay = o[0] - c_ne[0], o[1] - c_ne[1]
    w0, w1 = r0 + k * o[2], k * b[2]                        # 반지름(z) = r0 + k z  (z = −높이)
    A = b[0] ** 2 + b[1] ** 2 - w1 ** 2
    B = 2 * (ax * b[0] + ay * b[1] - w0 * w1)
    C = ax ** 2 + ay ** 2 - w0 ** 2
    if abs(A) < 1e-12:
        roots = [] if abs(B) < 1e-12 else [-C / B]
    else:
        D = B * B - 4 * A * C
        if D < 0:
            return None
        s = math.sqrt(D)
        roots = [(-B - s) / (2 * A), (-B + s) / (2 * A)]
    best = None
    for t in roots:
        if t <= 1e-6:
            continue
        z = o[2] + t * b[2]
        if -h <= z <= 0 and (best is None or t < best):
            best = t
    return best


def ray_disc(o, b, c, n, radius):
    t = ray_plane(o, b, n, float(n @ c))
    if t is None or np.linalg.norm(o + t * b - c) > radius:
        return None
    return t


class Scene:
    """지면 + 라바콘들 + 평면들 + 원판들. hit(o, b) → 거리 또는 None
    discs: (중심, 법선, 반지름) — 현장의 '30 cm 판' 같은 좁은 목표"""

    def __init__(self, cones=(), planes=(), discs=(), ground=True, r_max=180.0):
        self.cones = [np.asarray(c, float) for c in cones]
        self.planes = [(np.asarray(n, float) / np.linalg.norm(n), float(d)) for n, d in planes]
        self.discs = [(np.asarray(c, float), np.asarray(n, float) / np.linalg.norm(n), float(r)) for c, n, r in discs]
        self.ground, self.r_max = ground, r_max

    def hit(self, o, b):
        o, b = np.asarray(o, float), np.asarray(b, float)
        b = b / np.linalg.norm(b)
        ts = [ray_ground(o, b)] if self.ground else []
        ts += [ray_cone(o, b, c) for c in self.cones]
        ts += [ray_plane(o, b, n, d) for n, d in self.planes]
        ts += [ray_disc(o, b, c, n, r) for c, n, r in self.discs]
        ts = [t for t in ts if t is not None and t < self.r_max]
        return min(ts) if ts else None


def beam_from_gimbal(gimbal, pose):
    """실물 짐벌 되읽기 → (빔 원점, 단위 방향) world. roi_scan.beam_point 와 같은 계산"""
    j = gimbal.joints()
    if j is None:
        return None
    hz = gimbal.horizon() if hasattr(gimbal, "horizon") else None
    o = np.asarray(pose[0]) + rs.R_wb(*pose[1:]) @ rs.LIDAR_OFS_B
    d = rs.beam_point(pose, j[0], j[1], 1.0, hz) - o
    return o, d / np.linalg.norm(d)


class VirtualTF03:
    def __init__(self, scene, pose_fn, gimbal=None, beam_fn=None, rate_hz=100.0, noise=0.03, seed=0):
        """pose_fn(t=None) → roi_scan pose. gimbal 또는 beam_fn 중 하나. noise: 거리 잡음 표준편차 [m] (TF03 ±0.1 m 수준)"""
        if gimbal is None and beam_fn is None:
            raise ValueError("gimbal 또는 beam_fn 필요")
        self.scene, self.pose_fn, self.gimbal, self.beam_fn = scene, pose_fn, gimbal, beam_fn
        self.dt, self.noise = 1.0 / rate_hz, noise
        self.rng = np.random.default_rng(seed)
        self.q = deque(maxlen=1000)
        self.lock = threading.Lock()
        self.stop = False
        self.last_extra = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        nxt = time.time()
        while not self.stop:
            t = time.time()
            try:
                ob = self.beam_fn(t) if self.beam_fn is not None else beam_from_gimbal(self.gimbal, self.pose_fn(t))
            except Exception:
                ob = None
            if ob is not None:
                r = self.scene.hit(*ob)
                if r is not None:
                    r = max(0.1, r + float(self.rng.normal(0.0, self.noise)))
                with self.lock:
                    self.q.append((t, r))
            nxt += self.dt
            time.sleep(max(0.0, nxt - time.time()))

    def read_after(self, t0, timeout=0.3):
        end = time.time() + timeout
        while True:
            with self.lock:
                for t, r in self.q:
                    if t > t0:
                        return t, r
            if time.time() > end:
                return None
            time.sleep(0.002)

    def samples_between(self, t0, t1):
        with self.lock:
            return [(t, r, None) for t, r in self.q if t0 < t <= t1]

    def close(self):
        self.stop = True
