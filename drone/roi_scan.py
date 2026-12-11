"""
짐벌 LiDAR ROI 스캔 (2026-11-16, 팀 S500 roi_lidar_scan_node.py 의 흐름을 비행 코드용으로 다시 씀, 실물 미검증)

  A8 영상의 라바콘 상자(ROI) → 상자 주변을 TF03 로 N×M 점 스캔 → 국부 3D 점 → 지면 평면·물체 군집
  → 라바콘 위치·높이 차·드론 지면 높이

장비 (README "라이다(TF03) 장착 비교"): 라이다 짐벌 = SpeedyBee 2축, 바깥 롤·안쪽 피치, yaw 없음 (BGC3.0, SimpleBGC 2.2).
  TF03 은 A8 카메라 중심에서 오른쪽 15 cm, 같은 높이 (사용자 결정 2026-11-11). 관절 한계·속도는 실측 전 가정값.

카메라–라이다 간격 보정: 각 스캔 점을 '카메라 광선 위의 world 점'으로 만든 뒤, 라이다 위치에서 그 점을 겨눔
  (거리는 기압 높이로 구한 지면 교차 거리로 어림. 15 cm 간격이라 거리 어림이 50% 틀려도 조준 오차 < 0.5°).
  측정점은 그 순간의 실제 관절각·기체 자세로 world 좌표가 됨 → 스캔 중 기체가 흔들려도 점 위치는 맞음.

좌표: world NED (북, 동, 아래). 기체 FRD. yaw 북→동 +. 라이다 관절 jr = 롤(빔 오른쪽 +), jp = 피치(아래 +).
  빔(기체) = [cos jp, sin jr sin jp, cos jr sin jp]

인터페이스 (실기체·시뮬 공통):
  gimbal.command(roll_h, pitch_h)   BGC 각도 모드 = 수평 기준 롤·피치 [deg]
  gimbal.joints()  → (jr, jp, t)    실제 관절각 [deg] (실물: BGC 되읽기 + 기체 자세로 계산)
  gimbal.horizon() → (롤, 피치, t)  (있으면) 짐벌 IMU 수평 기준 각 [deg] → 빔 상하 각에 사용
  tf03.read_after(t0, timeout) → (t, r) 또는 None. r = None 이면 반사 없음
  pose_fn(t=None) → (pos_ned[3], roll, pitch, yaw) [m, rad]  기체 원점
"""
import math
import time

import numpy as np

CAM_OFS_B = np.array([0.015, -0.05, 0.032])     # 하방 카메라 렌즈 → A8 렌즈 (FRD) [m]  (2026-12-06 줄자 실측·대략값. S500 모델 값 [0.175, -0.07, 0.105])
LIDAR_OFS_B = np.array([0.005, 0.06, 0.027])    # 하방 카메라 렌즈 → 라이다 짐벌 회전 중심 (FRD) [m]  (2026-12-06 줄자 실측·대략값. S500 모델 값 [0.14, 0.08, 0.105])
ROLL_LIM, PITCH_MIN, PITCH_MAX = 60.0, 0.0, 120.0   # 관절 한계 [deg] — 실측 전 가정값
CONE_R0, CONE_H = 0.17, 0.70                    # 라바콘 바닥 반지름, 높이 [m] (Gazebo cone_field)
R_MAX = 60.0


# ---------------- 회전 ----------------
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def R_wb(roll, pitch, yaw):
    """기체 FRD → world NED"""
    return rz(yaw) @ ry(pitch) @ rx(roll)


def R_bl(jr_deg, jp_deg):
    """라이다 → 기체 (바깥 롤, 안쪽 피치). 빔 = x 축"""
    return rx(-math.radians(jr_deg)) @ ry(-math.radians(jp_deg))


def beam_body(jr_deg, jp_deg):
    return R_bl(jr_deg, jp_deg)[:, 0]


def joints_from_dir(d):
    """방향(기체) → (jr, jp) [deg], 한계로 자르기 전"""
    d = np.asarray(d, float) / np.linalg.norm(d)
    jp = math.degrees(math.acos(max(-1.0, min(1.0, d[0]))))
    jr = math.degrees(math.atan2(d[1], d[2])) if jp > 1e-6 else 0.0
    return jr, jp


def clip_joints(jr, jp):
    return max(-ROLL_LIM, min(ROLL_LIM, jr)), max(PITCH_MIN, min(PITCH_MAX, jp))


def horizon_angles(R_Lc):
    """라이다 회전(L = yaw 만 돈 수평 프레임 기준)의 수평 기준 롤·피치 [deg] (BGC 각도 모드 값)"""
    r = R_Lc[2]
    ph = math.degrees(math.asin(max(-1.0, min(1.0, -r[1]))))
    th = math.degrees(math.atan2(r[0], r[2]))
    return ph, th


def _row3(ph, th):
    return (rx(-math.radians(ph)) @ ry(-math.radians(th)))[2]


def joints_for_horizon(ph, th, roll, pitch, guess=(0.0, 45.0), it=30):
    """BGC 가 수평각 (ph, th) 를 맞출 때의 관절각 (기체 롤·피치 rad). 가우스-뉴턴"""
    R_Lb = ry(pitch) @ rx(roll)
    target = _row3(ph, th)
    x = np.array(guess, float)
    for _ in range(it):
        f = (R_Lb @ R_bl(*x))[2] - target
        if np.linalg.norm(f) < 1e-10:
            break
        J = np.zeros((3, 2)); e = 1e-4
        for k in range(2):
            dx = x.copy(); dx[k] += e
            J[:, k] = ((R_Lb @ R_bl(*dx))[2] - target - f) / e
        x -= np.linalg.lstsq(J, f, rcond=None)[0]
    return float(x[0]), float(x[1])


def aim_command(target_w, pose):
    """world 점 target_w 를 겨누는 (수평 기준 롤·피치 명령, 목표 관절각, 한계에 잘렸나)"""
    pos, roll, pitch, yaw = pose
    R = R_wb(roll, pitch, yaw)
    lid = np.asarray(pos) + R @ LIDAR_OFS_B
    jr, jp = joints_from_dir(R.T @ (np.asarray(target_w) - lid))
    jr_c, jp_c = clip_joints(jr, jp)
    ph, th = horizon_angles(ry(pitch) @ rx(roll) @ R_bl(jr_c, jp_c))
    return (ph, th), (jr_c, jp_c), (jr_c, jp_c) != (jr, jp)


def beam_point(pose, jr, jp, r, hz=None):
    """측정 → world 점. hz = 짐벌 IMU 가 잰 수평 기준 (롤, 피치) [deg] 가 있으면 빔의 상하 각은 그것으로
    (BGC 는 자체 IMU 로 수평을 잼 → 기체 자세 추정·시각 오차와 무관. lidscan_3: 기체 자세 ±1.4° 차이 → 25 m 에서 높이 0.6 m)"""
    pos, roll, pitch, yaw = pose
    R = R_wb(roll, pitch, yaw)
    b = R @ beam_body(jr, jp)
    if hz is not None:
        bz = float(_row3(hz[0], hz[1])[0])            # 빔 x 축의 아래 성분 = 수평 기준 회전 셋째 행 첫 값
        hn = math.hypot(b[0], b[1])
        if hn > 1e-6:
            s = math.sqrt(max(0.0, 1 - bz * bz)) / hn
            b = np.array([b[0] * s, b[1] * s, bz])
    return np.asarray(pos) + R @ LIDAR_OFS_B + r * b


# ---------------- 스캔 계획 ----------------
def pixel_ray_world(u, v, K, pan_deg, tilt_deg, yaw):
    """A8 픽셀 → world NED 단위 광선. A8 은 수평 안정화(롤 0), pan 은 기수 기준 오른쪽 +, tilt 아래 +"""
    x, y, z = np.linalg.inv(K) @ np.array([u, v, 1.0])
    d_cam = np.array([z, x, y])                          # (앞, 오른쪽, 아래)
    R_L = rz(math.radians(pan_deg)) @ ry(-math.radians(tilt_deg))
    d = rz(yaw) @ R_L @ d_cam
    return d / np.linalg.norm(d)


def plan_scan(box, K, img_wh, pan_deg, tilt_deg, pose, h_agl, n=13, m=11, expand=1.8, min_deg=6.0, min_deg_az=10.0):
    """상자 → 겨눌 world 점들 (뱀 모양 순서). h_agl = 기체 원점 지면 높이 어림 [m] (기압계)"""
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    # 창은 최소 ±3°: 영상–짐벌각 시각 오차·조준 오차를 흡수 (Gazebo lidscan: 상자 광선이 라바콘에서 최대 2.9° 빗나감)
    # 좌우는 최소 ±5°: 비행 중 창 중심이 라바콘에서 좌우로 ~3° 빗나감 (Gazebo lidsw2_1·2·4: 라바콘이 창 가장자리, 맞은 점 0)
    w = max((x2 - x1) * expand, K[0, 0] * math.radians(min_deg_az)); h = max((y2 - y1) * expand, K[1, 1] * math.radians(min_deg))
    W, H = img_wh
    us = np.clip(np.linspace(cx - w / 2, cx + w / 2, n), 0, W - 1)
    vs = np.clip(np.linspace(cy - h / 2, cy + h / 2, m), 0, H - 1)
    pos, roll, pitch, yaw = pose
    cam = np.asarray(pos) + R_wb(roll, pitch, yaw) @ CAM_OFS_B
    cam_h = h_agl - CAM_OFS_B[2]
    d_c = pixel_ray_world(cx, cy, K, pan_deg, tilt_deg, yaw)
    r_c = R_MAX if d_c[2] <= 0.02 else min(R_MAX, max(1.0, (cam_h - CONE_H / 2) / d_c[2]))
    pts = []
    for j, v in enumerate(vs):
        row = us if j % 2 == 0 else us[::-1]
        for u in row:
            d = pixel_ray_world(u, v, K, pan_deg, tilt_deg, yaw)
            r = R_MAX if d[2] <= 0.02 else min(R_MAX, max(1.0, cam_h / d[2]))
            pts.append(cam + d * min(r, 1.6 * r_c))
    return np.array(pts), cam + d_c * r_c


class RoiScanner:
    """블로킹 스캔 (작업 스레드에서 호출). 점마다: 명령 → 관절 도달(또는 시간 초과) → 그 뒤 TF03 한 번 → world 점"""

    def __init__(self, gimbal, tf03, pose_fn, settle_tol=1.0, settle_timeout=0.3, sample_timeout=0.3, freeze_xy=True,
                 sweep_dps=None):
        """freeze_xy: 스캔 동안 기체 위치(북·동·높이)는 시작 값으로 고정, 자세(롤·피치·yaw)만 측정 순간 값.
        제자리 비행 중 실제 이동보다 위치 추정(VO) 흔들림이 큼 (Gazebo lidscan_1: VO 가 37 s 동안 ±0.7 m 흔들려 점이 번짐)"""
        self.gimbal, self.tf03, self.pose_fn = gimbal, tf03, pose_fn
        self.settle_tol, self.settle_timeout, self.sample_timeout = settle_tol, settle_timeout, sample_timeout
        self.freeze_xy = freeze_xy
        self.sweep_dps = sweep_dps          # 있으면 연속 스윕 [deg/s] (tf03.samples_between 필요), 없으면 점마다 멈춤
        self._pos0 = None

    def _pose(self, t=None):
        p = self.pose_fn(t)
        return p if (not self.freeze_xy or self._pos0 is None) else (self._pos0, *p[1:])

    def scan(self, targets, abort=None):
        out = []
        t_start = time.time()
        self._pos0 = np.asarray(self.pose_fn()[0], float).copy()
        for k, tw in enumerate(targets):
            if abort is not None and abort():
                break
            (ph, th), (jr_t, jp_t), clipped = aim_command(tw, self._pose())
            self.gimbal.command(ph, th)
            t0 = time.time()
            while time.time() - t0 < self.settle_timeout:
                time.sleep(0.01)
                j = self.gimbal.joints()
                if j is not None and abs(j[0] - jr_t) < self.settle_tol and abs(j[1] - jp_t) < self.settle_tol:
                    break
            t_set = time.time() - t0
            s = self.tf03.read_after(time.time(), self.sample_timeout)
            j = self.gimbal.joints()
            hz = self.gimbal.horizon() if hasattr(self.gimbal, "horizon") else None
            if s is None or j is None:
                out.append(dict(k=k, ok=False, clipped=clipped))
                continue
            t_s, r = s
            pose = self._pose(t_s)
            rec = dict(k=k, ok=r is not None, clipped=clipped, t=t_s, jr=j[0], jp=j[1], r=r, t_settle=t_set, jt=(jr_t, jp_t), hz=hz,
                       aim_err=math.hypot(j[0] - jr_t, j[1] - jp_t), lidar=np.asarray(pose[0]) + R_wb(*pose[1:]) @ LIDAR_OFS_B)
            rec["pose"] = (np.asarray(pose[0]).copy(), *pose[1:])
            rec["extra"] = getattr(self.tf03, "last_extra", None)
            if r is not None:
                rec["p"] = beam_point(pose, j[0], j[1], r, hz)
            out.append(rec)
        return out, time.time() - t_start

    # ---- 연속 스윕 (2026-11-17) ----
    # 점마다 멈추는 방식은 점당 약 0.06 s + 도달 시간 초과 → 143점에 11~17 s. 그동안 정지비행 중인 드론이
    # 높이 ~1 m, 수평 1~3 m 움직여 지면이 울퉁불퉁해 보임 (Gazebo lidscan_1..5, 참값 자세로 다시 풀면 0.05~0.26 m).
    # → 줄마다 짐벌을 일정 속도로 쓸면서 TF03 (100 Hz) 측정을 전부 모음. 각 측정의 빔 방향 = 그 시각의 관절 되읽기 보간.
    def _poll_hist(self, hj, hh):
        j = self.gimbal.joints()
        if j is not None and (not hj or j[2] > hj[-1][0]):
            hj.append((j[2], j[0], j[1]))
        h = self.gimbal.horizon() if hasattr(self.gimbal, "horizon") else None
        if h is not None and (not hh or h[2] > hh[-1][0]):
            hh.append((h[2], h[0], h[1]))

    @staticmethod
    def _interp(hist, t):
        if not hist:
            return None
        a = np.array(hist)
        return float(np.interp(t, a[:, 0], a[:, 1])), float(np.interp(t, a[:, 0], a[:, 2]))

    def scan_sweep(self, targets, n_row, speed_dps=20.0, abort=None, rate_hz=100.0):
        out = []
        t_start = time.time()
        self._pos0 = np.asarray(self.pose_fn()[0], float).copy()
        hj, hh = [], []
        k = 0
        for i0 in range(0, len(targets), n_row):
            if abort is not None and abort():
                break
            pose = self._pose()
            cmds = [aim_command(tw, pose) for tw in targets[i0:i0 + n_row]]
            H = np.array([c[0] for c in cmds])                     # 수평 기준 (롤, 피치) 명령
            jt0 = cmds[0][1]
            self.gimbal.command(*H[0])
            t0 = time.time()
            while time.time() - t0 < self.settle_timeout:          # 줄 시작점 도달
                time.sleep(0.005)
                self._poll_hist(hj, hh)
                if hj and abs(hj[-1][1] - jt0[0]) < self.settle_tol and abs(hj[-1][2] - jt0[1]) < self.settle_tol:
                    break
            # 속도 = 빔 방향 각속도. 빔이 수평에 가까우면(피치 ~20°) 옆으로 쓸 때 롤이 1/sin(피치) 배 돎
            # (명령각 기준이면 줄당 0.8~1.2 s, Gazebo lidsw_1..5)
            o = np.asarray(pose[0]) + R_wb(*pose[1:]) @ LIDAR_OFS_B
            D = np.array(targets[i0:i0 + n_row]) - o
            D /= np.linalg.norm(D, axis=1, keepdims=True)
            seg = np.r_[0.0, np.cumsum(np.degrees(np.arccos(np.clip(np.sum(D[1:] * D[:-1], axis=1), -1.0, 1.0))))]
            T = max(seg[-1] / speed_dps, 0.05)
            t_row = time.time()
            while True:
                s = min(1.0, (time.time() - t_row) / T)
                self.gimbal.command(float(np.interp(s * seg[-1], seg, H[:, 0])), float(np.interp(s * seg[-1], seg, H[:, 1])))
                self._poll_hist(hj, hh)
                if s >= 1.0:
                    break
                time.sleep(1.0 / rate_hz)
            jt1 = cmds[-1][1]
            t1 = time.time()
            while time.time() - t1 < 0.2:                          # 짐벌이 줄 끝까지 따라올 때까지 측정 계속
                time.sleep(0.005)
                self._poll_hist(hj, hh)
                if hj and abs(hj[-1][1] - jt1[0]) < self.settle_tol and abs(hj[-1][2] - jt1[1]) < self.settle_tol:
                    break
            t_end = time.time()
            time.sleep(0.03)                                       # 마지막 되읽기가 측정 시각을 넘도록
            self._poll_hist(hj, hh)
            for t_s, r, extra in self.tf03.samples_between(t_row, t_end):
                j = self._interp(hj, t_s)
                if j is None:
                    continue
                hz = self._interp(hh, t_s)
                p_ = self._pose(t_s)
                clipped = abs(j[0]) >= ROLL_LIM - 0.5 or j[1] <= PITCH_MIN + 0.5 or j[1] >= PITCH_MAX - 0.5
                rec = dict(k=k, ok=r is not None, clipped=clipped, t=t_s, jr=j[0], jp=j[1], r=r, hz=hz, row=i0 // n_row,
                           lidar=np.asarray(p_[0]) + R_wb(*p_[1:]) @ LIDAR_OFS_B)
                rec["pose"] = (np.asarray(p_[0]).copy(), *p_[1:])
                rec["extra"] = extra
                if r is not None:
                    rec["p"] = beam_point(p_, j[0], j[1], r, hz)
                out.append(rec)
                k += 1
        return out, time.time() - t_start


# ---------------- 추정 ----------------
def fit_ground(P, thr=0.07, it=300, max_tilt_deg=15.0, rng=None):
    """RANSAC 지면 평면 (n·p = d, n 은 위쪽(−z) 방향). thr: 수 또는 점마다 배열 [m]. → (n, d, inlier mask) 또는 None"""
    rng = rng or np.random.default_rng(0)
    thr = np.broadcast_to(np.asarray(thr, float), (len(P),))
    if len(P) < 6:
        return None
    best = None
    cmin = math.cos(math.radians(max_tilt_deg))
    for _ in range(it):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n = n / np.linalg.norm(n)
        if n[2] > 0:
            n = -n                                       # 위쪽 = −z
        if -n[2] < cmin:
            continue
        inl = np.abs(P @ n - n @ a) < thr
        # 같은 수면 동률이면 더 낮은 평면 (라바콘 윗면 대신 지면)
        score = (inl.sum(), -(n @ a))
        if best is None or score > best[0]:
            best = (score, inl)
    if best is None or best[1].sum() < 5:
        return None
    Q = P[best[1]]
    c = Q.mean(0)
    _, _, vt = np.linalg.svd(Q - c)
    n = vt[2] if vt[2][2] < 0 else -vt[2]
    inl = np.abs(P @ n - n @ c) < thr
    return n, float(n @ c), inl


def clusters(P, radius=0.35):
    """수평 거리 radius 안이면 같은 군집 (union-find)"""
    N = len(P); par = list(range(N))

    def f(i):
        while par[i] != i:
            par[i] = par[par[i]]; i = par[i]
        return i
    for i in range(N):
        for j in range(i + 1, N):
            if np.hypot(*(P[i, :2] - P[j, :2])) < radius:
                par[f(i)] = f(j)
    g = {}
    for i in range(N):
        g.setdefault(f(i), []).append(i)
    return sorted(g.values(), key=len, reverse=True)


def estimate(recs, aim_center=None, obj_min_h=0.15, cone_r0=CONE_R0, cone_h=CONE_H, ang_noise_deg=0.35,
             cone_top_rng=(0.25, 1.1)):
    """스캔 기록 → dict(ok, cone_ne, cone_top, ground_d, n_hit, n_obj, objects, agl_lidar, ...)"""
    hits = [r for r in recs if r.get("ok")]
    res = dict(ok=False, n_pts=len(recs), n_hit=len(hits))
    if len(hits) < 8:
        res["why"] = "반사 점 부족"
        return res
    P = np.array([r["p"] for r in hits])
    L = np.array([r["lidar"] for r in hits])
    rng_ = np.linalg.norm(P - L, axis=1)
    # 먼 지면은 비스듬히 맞아 높이 흩어짐이 큼 (각도 잡음 × 거리) → 문턱을 거리에 비례 (lidscan_2·3: 22~26 m 지면 ±0.1 m)
    thr = np.maximum(0.07, rng_ * math.radians(ang_noise_deg))
    g = fit_ground(P, thr)
    if g is None:
        res["why"] = "지면 평면 못 찾음"
        return res
    n, d, inl = g
    hgt = P @ n - d                                     # 지면 위 높이 (+ 위)
    res.update(ground_n=n, ground_d=d, n_ground=int(inl.sum()),
               ground_tilt_deg=math.degrees(math.acos(min(1.0, -n[2]))),
               agl_lidar=float(np.median(L @ n - d)))
    idx = np.where(hgt > np.maximum(obj_min_h, 1.5 * thr))[0]
    if len(idx) == 0:
        res["why"] = "지면 위 물체 없음"
        return res
    objs = []
    for c in clusters(P[idx]):
        ii = idx[c]
        Pi, hi, Li = P[ii], hgt[ii], L[ii]
        # 라바콘 앞면을 맞은 점 → 그 높이의 반지름만큼 빔 방향(수평) 안쪽으로 = 중심
        cen = []
        for p, h, l in zip(Pi, hi, Li):
            u = p[:2] - l[:2]
            nu = np.linalg.norm(u)
            rr = cone_r0 * max(0.0, 1 - min(h, cone_h) / cone_h)
            cen.append(p[:2] + (u / nu * rr if nu > 1e-6 else 0))
        cen = np.median(np.array(cen), axis=0)
        ang = float("nan")
        if aim_center is not None:                   # 카메라 상자 중심 광선과의 각도 (라이다 위치 기준)
            o = L.mean(0); a1 = np.asarray(aim_center) - o; a2 = Pi.mean(0) - o
            ang = math.degrees(math.acos(max(-1.0, min(1.0, a1 @ a2 / np.linalg.norm(a1) / np.linalg.norm(a2)))))
        objs.append(dict(n=len(ii), center_ne=cen, top=float(hi.max()), centroid_ne=Pi[:, :2].mean(0), ang_deg=ang))
    # 라바콘 후보 = 높이가 라바콘 크기인 군집 (책상·캐노피 같은 큰 장애물 제외), 그중 카메라 방향에 가장 가까운 것
    cand = [o for o in objs if cone_top_rng[0] <= o["top"] <= cone_top_rng[1]]
    if not cand:
        res.update(objects=objs, why="라바콘 크기 물체 없음")
        return res
    tgt = min(cand, key=lambda o: (o["ang_deg"] if o["ang_deg"] == o["ang_deg"] else 0.0, -o["n"]))
    res.update(ok=True, cone_ne=tgt["center_ne"], cone_top=tgt["top"], n_obj=tgt["n"], objects=objs)
    return res


def run_roi_scan(scanner, box, K, img_wh, pan_deg, tilt_deg, pose_cap, h_agl, n=13, m=11, expand=1.8, abort=None):
    """상자 하나 → 스캔 → 추정. 반환 (결과 dict, 기록)"""
    targets, aim_c = plan_scan(box, K, img_wh, pan_deg, tilt_deg, pose_cap, h_agl, n, m, expand)
    sw = getattr(scanner, "sweep_dps", None)
    recs, dt = scanner.scan_sweep(targets, n, sw, abort) if sw else scanner.scan(targets, abort)
    res = estimate(recs, aim_center=aim_c)
    res["scan_s"] = dt
    res["aim_center"] = aim_c
    if res.get("ok"):
        pos = np.asarray(scanner._pose()[0])
        res["range_h"] = float(np.hypot(*(res["cone_ne"] - pos[:2])))
    return res, recs
