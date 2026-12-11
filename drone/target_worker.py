"""
target 측정 스레드 — 메인 루프(하방 카메라·추종)와 나란히 돌면서 target–로버 거리를 계산

  메인 루프 ──(매 프레임 기록)──▶ History: 시각별 드론 위치(VO)·yaw·지면 높이·로버 위치(태그로 봤을 때)
                                     ▲
  TargetWorker (별도 스레드)          │ '짐벌 프레임이 찍힌 순간' 값 조회
    짐벌 영상 → YOLO → TargetTracker(짐벌 추적 + target 지면 위치)
      → target world 위치 = 그 순간 드론 위치 + 기수 기준 상대위치
      → 로버 world 위치 = 같은 순간(±0.15초) 하방 카메라로 본 로버  ← 드론 위치 오차가 상쇄됨
                          (그 순간 로버가 안 보였으면 칼만필터 예측값, '예측' 표시)
      → target–로버 거리
    target 을 놓치면 짐벌로 탐색 (좌우 훑기)
"""
import math
import threading
import time
from collections import deque

import numpy as np

from target_tracker import TargetTracker, to_world, aim_angles, project_level
from latency_estimator import LatencyEstimator


class History:
    """메인 루프가 매 프레임 남기는 기록. 시각은 time.time() (짐벌 스레드와 같은 시계)"""

    def __init__(self, seconds=5.0):
        self.buf = deque()
        self.seconds = seconds
        self.lock = threading.Lock()

    def add(self, t, xy, yaw, h_vert, rover_w=None, rover_hdg=None):
        """rover_hdg: 하방 영상 태그 방향으로 잰 로버 기수 (world, 북에서 동쪽으로) — 팀 약속 형식 송신용 (2026-11-23)"""
        with self.lock:
            self.buf.append((t, np.asarray(xy, float).copy(), yaw, h_vert,
                             None if rover_w is None else np.asarray(rover_w, float).copy(), rover_hdg))
            while self.buf and t - self.buf[0][0] > self.seconds:
                self.buf.popleft()

    def _pair(self, t):
        with self.lock:
            b = list(self.buf)
        if not b:
            return None
        if t <= b[0][0]:
            return b[0], b[0], 0.0
        if t >= b[-1][0]:
            return b[-1], b[-1], 0.0
        lo, hi = 0, len(b) - 1
        while hi - lo > 1:                         # 이진 탐색
            mid = (lo + hi) // 2
            if b[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, c = b[lo], b[hi]
        return a, c, (t - a[0]) / max(1e-6, c[0] - a[0])

    def at(self, t):
        """시각 t 의 (드론 xy, yaw, 지면 높이) — 보간"""
        p = self._pair(t)
        if p is None:
            return None
        a, c, w = p
        dyaw = (c[2] - a[2] + math.pi) % (2 * math.pi) - math.pi
        return a[1] + w * (c[1] - a[1]), a[2] + w * dyaw, a[3] + w * (c[3] - a[3])

    def yaw_at(self, t):
        r = self.at(t)
        return 0.0 if r is None else r[1]

    def rover_hdg_near(self, t, tol=0.15):
        """시각 t 근처(±tol)에 잰 로버 기수 (가장 가까운 것) 또는 None"""
        with self.lock:
            c = [(abs(e[0] - t), e[5]) for e in self.buf if e[5] is not None and abs(e[0] - t) <= tol]
        return min(c, key=lambda q: q[0])[1] if c else None

    def rover_near(self, t, tol=0.15):
        """시각 t 근처(±tol)에 하방 카메라로 실제로 본 로버 위치 (가장 가까운 것)"""
        with self.lock:
            cands = [(abs(e[0] - t), e[4]) for e in self.buf if e[4] is not None and abs(e[0] - t) <= tol]
        return min(cands, key=lambda x: x[0])[1] if cands else None

    def latest(self):
        with self.lock:
            return self.buf[-1] if self.buf else None


class TargetWorker(threading.Thread):
    def __init__(self, source, detector, gimbal, K, history, rover_predict=None, rover_age=None, rover_label=None,
                 latency=0.2, search_tilts=(15.0, 45.0), search_pan=120.0, on_result=None,
                 min_height=2.0, min_depression_deg=12.0, auto_latency=False, lidar=None):
        """
        source        : 짐벌 영상 (cv2.VideoCapture 처럼 read() → (ok, frame))
        detector      : frame → (u, v) 또는 None   (YoloTarget 등)
        gimbal        : SiyiGimbal
        K             : 짐벌 카메라 내부행렬
        history       : History
        rover_predict : 함수() → 로버 예측 world 위치 (칼만필터) 또는 None
        on_result     : 결과 dict 를 받을 함수 (로버 전송 등). 없으면 출력만
        auto_latency  : True 면 비행 중 영상 지연을 스스로 추정해 trk.latency 에 조금씩 반영 (latency_estimator.py)
        lidar         : roi_scan.RoiScanner (짐벌 LiDAR). 있으면 라바콘 확정 → ROI 스캔 → 그 위치를 로버에 보냄
        """
        super().__init__(daemon=True)
        self.src, self.detector, self.g, self.hist = source, detector, gimbal, history
        self.rover_predict = rover_predict
        self.rover_age = rover_age              # 함수() → 로버를 마지막으로 본 뒤 지난 시간 [s]
        self.rover_label = rover_label          # 함수() → 예측 로버 위치의 출처 이름 ("로버예측" / "로버오도메트리")
        self.max_predict_age = 3.0              # 로버를 못 본 지 이 시간 넘으면 거리 계산 안 함 (예측 못 믿음)
        self.trk = TargetTracker(gimbal, K, latency=latency)
        self.search_tilts, self.search_pan = search_tilts, search_pan
        self.on_result = on_result
        self.min_height, self.min_depression_deg = min_height, min_depression_deg
        self.stop_flag = False
        self.result = None                      # 최신 결과
        self.lock = threading.Lock()
        self._scan_i = 0
        self._scan_t = 0.0
        self.scan_dwell = 1.0                   # 훑기 한 칸에 머무는 시간 [s] (짐벌 이동 + YOLO 몇 프레임)
        self.n_scan_cycles = 0                  # 훑기 한 바퀴를 다 돌고도 못 찾은 횟수
        self._yaw_req = None                    # 못 찾았을 때 드론에 요청하는 기수 방향 (world, rad)
        self.t_first_found = None
        self.n_frames = 0
        self.last_view = None                   # (frame, det, state) — 화면 표시용
        self.frame_log = []                     # (도착시각, 검출여부, 결과채택여부, 사유) — 공백 원인 분석용
        # 라바콘 위치 기억: 채택된 위치들의 중앙값 (라바콘은 움직이지 않음)
        self._mem = deque(maxlen=40)
        self.memory = None
        self.outlier_min_m, self.outlier_frac = 1.5, 0.15     # 허용 편차: max(1.5 m, 거리의 15%)
        self.n_outlier = 0
        self.outlier_reset = 8                 # 연속 8번 거부되면 기억 초기화
        self._n_rej = 0
        self.n_mem_reset = 0
        # (1) 크기 검사: 계산한 거리에서 라바콘이 보여야 할 크기보다 훨씬 큰 상자는 버림 (자기 프레임·프로펠러, 가까운 물체).
        #     상한만 둠 — 위에서 내려다보거나 일부만 보이면 작게 보이는 게 정상 (2026-11-06, Gazebo aboveh_1:
        #     짐벌이 수평 근처에서 S500 빨간 프레임 암 + 프로펠러를 'YOLO+주황' 으로 잡아 로버가 22 m 엉뚱한 곳으로 감)
        self.cone_h, self.cone_base = 0.70, 0.38       # 라바콘 높이·밑면 지름 [m] ← 실제 라바콘 실측값으로
        self.size_max_ratio = 2.5
        self.n_size_rej = 0
        # (2) 첫 발견 확인: confirm_s 초 안에 confirm_n 번, 위치가 max(1.5 m, 거리의 15%) 안에 모여야 확정 → 로버에 전송.
        #     라바콘은 바닥에 고정 → 드론·짐벌이 움직여도 같은 위치. 순간 오검출·자기 몸체는 흩어지거나 한 번뿐
        self.confirm_n, self.confirm_s = 4, 3.0
        self._cand = []                                 # 확정 전 후보: (t, world 위치, 거리)
        self.n_confirm_drop = 0
        # (3) 짐벌이 빠르게 돌 때 잰 위치는 버림: 영상 지연을 0.07 s 틀리게 알면 회전 속도 x 0.07 s 만큼 각도가 틀림
        #     (Gazebo rand_17: 실제 지연 0.27 s / 코드 0.20 s, 훑는 중에 잡은 라바콘 위치가 18 m 틀려 로버가 엉뚱한 곳으로.
        #      randdet_4: 같은 이유로 위치가 흩어져 확정이 21 s 늦어짐). world 방향(기수 + pan) 회전 속도 기준
        self.max_slew_dps = 20.0
        self.n_slew_rej = 0
        # (4) 영상 지연 자동 추정: 라바콘을 확정한 뒤, 기억 위치 근처(lat_gate_deg 안)의 검출만 씀 (오검출·로버 제외).
        #     게이트를 넓게 두는 이유: 지연이 틀리면 짐벌이 도는 동안 검출이 기억 위치에서 수 도 벗어남 — 그게 추정의 정보
        self.lat_est = LatencyEstimator(init=latency) if auto_latency else None
        self.lat_gate_deg = 15.0
        # (5) 짐벌 LiDAR ROI 스캔 (roi_scan.py, 2026-11-16). 확정 뒤 첫 전송 전에 한 번 → 로버는 아직 출발 전이라 드론도 제자리.
        #     라이다 짐벌은 yaw 가 없어(롤 한계) 라바콘이 옆이면 먼저 기수를 라바콘 쪽으로 돌림 (search_yaw 로 요청).
        #     스캔 위치가 카메라 위치에서 max(3 m, 거리 30%) 넘게 떨어지면 다른 물체로 보고 버림 → 카메라 위치 사용.
        self.lidar = lidar
        self.scan_state = None                  # None → "yaw" → "done" / "fail"
        self.scan_res = None
        self.lidar_cone = None                  # 채택된 스캔 위치 (world) — 있으면 기억·전송 위치로 고정
        self.scan_dbg = None
        self._lidar_seeded = False
        self._scan_yaw = None
        self._t_scan_req = None
        self.scan_yaw_timeout = 8.0             # 기수 돌리기 최대 대기 [s]
        self.scan_roll_max = 50.0               # 롤 관절이 이 각도 안이면 바로 스캔 [deg] (한계 60° 가정)
        self.scan_gate_m, self.scan_gate_frac = 2.5, 0.20
        self.scan_min_top, self.scan_min_pts = 0.30, 2          # 라바콘(0.70 m)으로 볼 최소 높이·점 수 (lidscan_1: 0.19 m 짜리 잡음 채택)

    def _scan(self, now):
        """
        라바콘 위치를 아직 모를 때 짐벌로 훑기
          pan  : −120° ~ +120° 5칸 (60° 간격, 화각 81° 라 칸끼리 겹침) → 기수 기준 ±160° 를 봄
          tilt : 15° (멀리, 수평 근처) / 45° (가까이) 두 줄 → 고도 8 m 기준 약 3 m ~ 30 m 이상
          한 바퀴(10칸)를 다 돌고도 못 찾으면 → 짐벌이 못 보는 뒤쪽(±160° 밖)을 보도록 드론 기수를 180° 돌려 달라고 요청
        """
        if now - self._scan_t < self.scan_dwell:
            return
        self._scan_t = now
        pans = np.linspace(-self.search_pan, self.search_pan, 5)
        seq = [(p, t) for t in self.search_tilts for p in (pans if (self.search_tilts.index(t) % 2 == 0) else pans[::-1])]
        if self._scan_i > 0 and self._scan_i % len(seq) == 0:
            self.n_scan_cycles += 1
            cur = self.hist.latest()
            if cur is not None:
                self._yaw_req = (cur[2] + math.pi + math.pi) % (2 * math.pi) - math.pi
        pan, tilt = seq[self._scan_i % len(seq)]
        self._scan_i += 1
        self.g.set_angles(pan, tilt)

    def search_yaw(self):
        """라바콘을 아직 못 찾았고 훑기 한 바퀴가 끝났으면, 드론이 향해야 할 기수 방향 (world, rad). 아니면 None"""
        return None if self.memory is not None else self._yaw_req

    def scan_yaw(self):
        """LiDAR 스캔 대기 중이면 라바콘 쪽 기수 방향 (world, rad) — 다른 기수 정책보다 우선. 아니면 None"""
        return self._scan_yaw if self.scan_state in ("yaw", "scan") else None     # 스캔 중에도 기수 고정

    def _lidar_step(self, det, out, cand_w, dist_g):
        """확정 직후 호출. True 면 아직 전송하지 말 것 (기수 돌리는 중). 스캔은 이 스레드에서 블로킹 (~5 s)"""
        import roi_scan as rs
        now = time.time()
        if self.scan_state is None:
            self.scan_state, self._t_scan_req = "yaw", now
        pose = self.lidar.pose_fn()
        aim_pt = np.array([cand_w[0], cand_w[1], -self.cone_h / 2])           # pose z = −h → 지면 z = 0, 라바콘 중간
        _, (jr, jp), clipped = rs.aim_command(aim_pt, pose)
        self._scan_yaw = math.atan2(cand_w[1] - pose[0][1], cand_w[0] - pose[0][0])
        # 기수가 아직 돌고 있으면 기다림: 회전 중엔 영상 지연만큼 각도가 어긋남 (lidscan_2: 스캔 창이 라바콘에서 5° 빗나감)
        yaw_err = abs((self._scan_yaw - pose[3] + math.pi) % (2 * math.pi) - math.pi)
        y_now, y_ago = self.hist.yaw_at(now), self.hist.yaw_at(now - 0.3)
        turning = abs((y_now - y_ago + math.pi) % (2 * math.pi) - math.pi) / 0.3 > math.radians(3.0)
        # A8 도 멈춰 있어야 함: 짐벌이 도는 중이면 영상–각도 시각 차이만큼 상자 광선이 빗나감 (lidscan 1·3: 2.5~2.9°)
        a_now, a_ago = self.g.angles_at(now), self.g.angles_at(now - 0.5)
        turning = turning or a_now is None or a_ago is None or             math.hypot(a_now[0] - a_ago[0], a_now[1] - a_ago[1]) / 0.5 > 2.0 or (out.get("err_deg") or 0.0) > 2.0
        if (clipped or abs(jr) > self.scan_roll_max or yaw_err > math.radians(8) or turning)                 and now - self._t_scan_req < self.scan_yaw_timeout:
            return True
        box = det.get("box") if isinstance(det, dict) else None
        ang = self.g.angles_at(out["t_capture"])
        if box is None or ang is None:
            self.scan_state = "fail"; self.scan_res = dict(ok=False, why="상자·짐벌각 없음")
            return False
        self.scan_state = "scan"
        W, H = int(2 * self.trk.K[0, 2] + 0.5), int(2 * self.trk.K[1, 2] + 0.5)
        # 계획은 '촬영 순간' 기수로 (A8 pan 은 촬영 순간 기체 기준)
        pose_cap = (pose[0], pose[1], pose[2], out["yaw_capture"])
        res, recs = rs.run_roi_scan(self.lidar, box, self.trk.K, (W, H), ang[0], ang[1], pose_cap, self._h_now(pose))
        self.scan_dbg = dict(box=box, ang=ang, pose=(np.asarray(pose[0]).copy(), *pose[1:]), recs=recs, cand_w=np.asarray(cand_w).copy(),
                             t_capture=out["t_capture"])
        res["cam_w"] = np.asarray(cand_w).copy()
        res["t_wait_yaw"] = now - self._t_scan_req
        self.scan_res = res
        if res.get("ok"):
            gap = float(np.hypot(*(res["cone_ne"] - cand_w)))
            res["gap_cam"] = gap
            if res["cone_top"] < self.scan_min_top or res["n_obj"] < self.scan_min_pts:
                self.scan_state = "fail"; res["why"] = f"물체 높이 {res['cone_top']:.2f} m / 점 {res['n_obj']} 개 — 라바콘 아님"
            elif gap <= max(self.scan_gate_m, self.scan_gate_frac * dist_g):
                self.lidar_cone = np.asarray(res["cone_ne"], float).copy()
                self.scan_state = "done"
            else:
                self.scan_state = "fail"; res["why"] = f"카메라 위치와 {gap:.1f} m 차이"
        else:
            self.scan_state = "fail"
        print(f"[라이다] 스캔 {'채택' if self.scan_state == 'done' else '실패'}: " +
              (f"라바콘 ({res['cone_ne'][0]:.2f}, {res['cone_ne'][1]:.2f}) 카메라와 {res.get('gap_cam', float('nan')):.2f} m, "
               f"꼭대기 {res['cone_top']:.2f} m, 라이다 지면높이 {res['agl_lidar']:.2f} m, " if res.get("ok") else f"{res.get('why')}, ") +
              f"반사 {res['n_hit']}/{res['n_pts']}, 스캔 {res['scan_s']:.1f} s, 기수 대기 {res['t_wait_yaw']:.1f} s", flush=True)
        return False

    def _h_now(self, pose):
        """pose 의 기체 지면 높이 (pose z = −h 로 만든 경우)"""
        return -float(np.asarray(pose[0])[2])

    def cone_world(self):
        """기억한 라바콘 world 위치 (없으면 None) — 메인 루프가 기체 방향 제한에 사용"""
        return None if self.memory is None else self.memory.copy()

    def _expected_px(self, t_cap):
        """기억 위치가 '이 프레임'에서 보일 픽셀 (검출기 게이트용)"""
        if self.memory is None:
            return None
        st = self.hist.at(t_cap); ang = self.g.angles_at(t_cap)
        if st is None or ang is None:
            return None
        xy, yaw, h = st
        dv = self.memory - xy
        c, s = math.cos(yaw), math.sin(yaw)
        return project_level(c * dv[0] + s * dv[1], -s * dv[0] + c * dv[1], h - 0.35, self.trk.K, *ang)

    ROVER_AVOID_R = 0.43       # [m] 로버 중심에서 이 안의 검출은 버림 (로버 반대각 0.33 + 여유). 라바콘 옆 정지 시 중심 간 0.70 m

    def _rover_px(self, t_cap):
        """로버가 '이 프레임'에서 보일 자리 (u, v, 반지름px) — 검출기가 로버를 라바콘으로 착각하지 않게"""
        rv = self.hist.rover_near(t_cap, tol=0.3)
        if rv is None and self.rover_predict is not None:
            rv = self.rover_predict()
        st = self.hist.at(t_cap); ang = self.g.angles_at(t_cap)
        if rv is None or st is None or ang is None:
            return None
        xy, yaw, h = st
        dv = np.asarray(rv, float) - xy
        c, s = math.cos(yaw), math.sin(yaw)
        f, r, d = c * dv[0] + s * dv[1], -s * dv[0] + c * dv[1], h - 0.2
        px = project_level(f, r, d, self.trk.K, *ang)
        if px is None:
            return None
        rng = math.sqrt(f * f + r * r + d * d)
        return px[0], px[1], self.trk.K[0, 0] * self.ROVER_AVOID_R / max(rng, 0.5)

    def _aim_memory(self):
        """놓쳤을 때: 훑지 않고 기억한 위치로 바로 짐벌을 돌림 (드론이 방향을 틀어도 곧바로 다시 봄)"""
        cur = self.hist.latest()
        if cur is None or self.memory is None:
            return False
        pan, tilt = aim_angles(self.memory, cur[1], cur[2], cur[3])
        last = self.trk.last_cmd
        if last is None or math.hypot(pan - last[0], tilt - last[1]) > self.trk.deadband:
            self.trk.last_cmd = self.g.set_angles(pan, tilt)
        return True

    def _feed_latency(self, det, t_arr):
        """지연 추정기에 검출 기록 → 믿을 만하면 추적기 지연을 바꿈"""
        if det is not None and self.memory is not None:
            center = det["center"] if isinstance(det, dict) else det
            exp = self._expected_px(t_arr - self.trk.latency)
            if exp is not None:
                gate_px = self.trk.K[0, 0] * math.tan(math.radians(self.lat_gate_deg))
                if math.hypot(center[0] - exp[0], center[1] - exp[1]) <= gate_px:
                    self.lat_est.add(t_arr, center, self.trk.K, self.g.angles_at, self.hist.yaw_at)
        new = self.lat_est.update(t_arr)
        if new is not None:
            self.trk.latency = new
            e = self.lat_est
            print(f"[지연] 추정 {e.est:.3f} s (대비 {e.quality:.1f}, 회전 {e.motion:.0f}°/s) → 적용 {new:.3f} s")

    def run(self):
        while not self.stop_flag:
            ok, frame = self.src.read()
            # 영상이 도착한 시각 (소스가 알려주면 그것, 아니면 지금). YOLO 가 느려 프레임을 건너뛸 때도 지연 보정이 맞도록
            t_arr = getattr(self.src, "t_arrival", None) or time.time()
            if not ok:
                time.sleep(0.01)
                continue
            self.n_frames += 1
            if getattr(self.detector, "wants_avoid", False):
                t_c = t_arr - self.trk.latency
                det = self.detector(frame, expected=self._expected_px(t_c), avoid=self._rover_px(t_c))
            elif getattr(self.detector, "wants_expected", False):
                det = self.detector(frame, expected=self._expected_px(t_arr - self.trk.latency))
            else:
                det = self.detector(frame)
            cur = self.hist.latest()
            if cur is None:
                continue
            yaw_now = cur[2]
            # 촬영 순간의 지면 높이
            t_cap = t_arr - self.trk.latency
            st = self.hist.at(t_cap)
            h = st[2] if st else None
            out = self.trk.update(det, t_arr, yaw_now, self.hist.yaw_at, h_agl=h)
            if self.lat_est is not None:
                self._feed_latency(det, t_arr)
            self.last_view = (frame, det, out["state"])
            if out["state"] in ("LOST", "HOLD") and det is None:
                self.frame_log.append((t_arr, False, False, "lost"))
                if not self._aim_memory() and out["state"] == "LOST":
                    self._scan(t_arr)                      # 아직 한 번도 위치를 못 구했으면 훑기
                continue
            if out["state"] != "TRACK" or out["rel"] is None or st is None:
                self.frame_log.append((t_arr, det is not None, False, "no_det" if det is None else "no_rel"))
                continue
            if self.max_slew_dps:
                t_c = out["t_capture"]
                a1, a0 = self.g.angles_at(t_c), self.g.angles_at(t_c - 0.1)
                if a1 is not None and a0 is not None:
                    dyaw = math.degrees((self.hist.yaw_at(t_c) - self.hist.yaw_at(t_c - 0.1) + math.pi) % (2 * math.pi) - math.pi)
                    rate = math.hypot((a1[0] - a0[0]) + dyaw, a1[1] - a0[1]) / 0.1
                    if rate > self.max_slew_dps:
                        self.n_slew_rej += 1
                        self.frame_log.append((t_arr, True, False, "slew"))
                        continue
            # 기하가 나쁘면 위치 계산 버림: 고도가 낮거나 거의 수평으로 보면 '평지와 만나는 점'이 크게 흔들림
            # (SITL 데모 착륙 구간에서 235m 같은 값이 나온 원인)
            depression = math.degrees(math.atan2(h, float(np.hypot(*out["rel"])))) if h else 0.0
            if h is None or h < self.min_height or depression < self.min_depression_deg:
                self.frame_log.append((t_arr, True, False, "geometry"))
                continue
            dist_g = float(np.hypot(*out["rel"]))
            box = det.get("box") if isinstance(det, dict) else None
            if box is not None:
                dep = math.atan2(h - self.cone_h / 2, dist_g)                     # 라바콘 중간 높이를 내려다보는 각
                slant = math.hypot(dist_g, h - self.cone_h / 2)
                exp_px = self.trk.K[1, 1] * (self.cone_h * math.cos(dep) + self.cone_base * math.sin(dep)) / max(0.5, slant)
                if (box[3] - box[1]) > self.size_max_ratio * exp_px:
                    self.n_size_rej += 1
                    self.frame_log.append((t_arr, True, False, "size"))
                    continue
            self.frame_log.append((t_arr, True, True, "ok"))
            drone_xy = st[0]
            target_w = to_world(drone_xy, out["yaw_capture"], out["rel"])
            if self.memory is None:
                # 첫 발견 확인 (확정 전에는 로버에 안 보냄)
                self._cand = [c for c in self._cand if t_arr - c[0] <= self.confirm_s] + [(t_arr, target_w, dist_g)]
                med = np.median(np.array([c[1] for c in self._cand]), axis=0)
                close = [c for c in self._cand if np.linalg.norm(c[1] - med) <= max(1.5, 0.15 * c[2])]
                if len(close) < self.confirm_n:
                    self.frame_log[-1] = (t_arr, True, False, "confirming")
                    if len(self._cand) > 2 * self.confirm_n and len(close) < len(self._cand) // 2:
                        self.n_confirm_drop += 1; self._cand = self._cand[-1:]    # 흩어진 후보만 쌓임 → 새로 시작
                    continue
                for c in close[:-1]:
                    self._mem.append(c[1])                                       # 확인에 쓴 위치도 기억에 넣음
            # 라바콘은 움직이지 않음 → 기억 위치에서 크게 벗어난 값은 오검출로 보고 버림
            # (SITL: YOLO 오검출이 그대로 들어가 19m 짜리 거리 오차가 나왔던 것 방지)
            if self.memory is not None and len(self._mem) >= 10:
                lim = max(self.outlier_min_m, self.outlier_frac * float(np.hypot(*out["rel"])))
                if np.linalg.norm(target_w - self.memory) > lim:
                    self._n_rej += 1
                    if self._n_rej < self.outlier_reset:
                        self.frame_log[-1] = (t_arr, True, False, "outlier")
                        self.n_outlier += 1
                        continue
                    # 연속으로 계속 거부되면 '기억이 틀렸다'고 보고 새로 시작 (잘못된 기억에 갇히는 것 방지 — SITL 에서 발생)
                    self._mem.clear(); self.n_mem_reset += 1
            self._n_rej = 0
            if self.t_first_found is None:
                self.t_first_found = time.time()
            self._mem.append(target_w)
            self.memory = np.median(np.array(self._mem), axis=0)
            if self.lidar is not None and self.scan_state in (None, "yaw"):
                # 확정됨(기억 있음 → 놓쳐도 짐벌이 기억 위치를 봄). 스캔 끝날 때까지 로버에 안 보냄 → 로버·드론 제자리
                if self._lidar_step(det, out, self.memory, dist_g):
                    self.frame_log[-1] = (t_arr, True, False, "lidar_yaw")
                    continue
            if self.lidar_cone is not None and not self._lidar_seeded:
                # 스캔 위치 채택 → 첫 전송은 스캔 위치. 기억(중앙값)에 절반을 스캔 값으로 채워 시작하고, 이후는 카메라 측정이 이어받음.
                # world 고정으로 계속 보내면 안 됨: VO 위치가 흘러가면 '드론 기준' 상대 위치가 틀어짐
                # (lidscan_5: 고정 → 로버 1.83 m 빗나감. 카메라는 매번 드론 기준으로 다시 재서 흐름이 상쇄됨)
                self._mem.clear()
                for _ in range(self._mem.maxlen // 2):
                    self._mem.append(self.lidar_cone.copy())
                self.memory = self.lidar_cone.copy()
                target_w = self.lidar_cone.copy()
                self._lidar_seeded = True
            rover_w = self.hist.rover_near(out["t_capture"])
            src = "동시관측"
            age = None
            if rover_w is None and self.rover_predict is not None:
                age = self.rover_age() if self.rover_age else None
                # 로버를 못 본 지 오래면 예측 위치를 쓰지 않음: 가려진 채 꺾으면 예측이 10 m 넘게 틀림 (SITL 우회 시험)
                if age is None or age <= self.max_predict_age:
                    rover_w = self.rover_predict(); src = self.rover_label() if self.rover_label else "로버예측"
            dist = None if rover_w is None else float(np.linalg.norm(target_w - rover_w))
            res = dict(t=out["t_capture"], target_w=target_w, rover_w=rover_w, dist=dist,
                       rover_src=src if rover_w is not None else None,
                       gimbal_err_deg=out["err_deg"], target_rel=out["rel"],
                       rover_age=0.0 if (rover_w is not None and src == "동시관측") else age)
            with self.lock:
                self.result = res
            if self.on_result:
                self.on_result(res)

    def latest(self, max_age=1.0):
        with self.lock:
            r = self.result
        if r is None or time.time() - r["t"] > max_age:
            return None
        return r

    def stop(self):
        self.stop_flag = True
