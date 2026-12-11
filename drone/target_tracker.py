"""
target(라바콘) 추적: YOLO 박스 → 짐벌을 돌려 화면 중앙에 유지 + target 위치 계산

  1) YOLO 박스 중심 픽셀 (u, v) → 카메라 광선
  2) '그 프레임이 찍힌 순간'의 짐벌 각도(pan, tilt)로 광선을 수평 좌표(기수 기준 앞/오른쪽/아래)로 회전
       영상은 약 0.2초 늦게 도착 → 도착 시각의 각도를 쓰면 짐벌이 도는 중엔 엉뚱한 방향이 됨
  3) 그 방향을 화면 중앙에 두는 짐벌 각도 = 목표각 → 절대각 명령(0x0E)
       pan 은 '기체 기준'이라, 프레임 이후 기체가 돈 만큼(yaw 변화) 빼 줌
  4) 위치: 광선이 '고도 h 아래 평평한 지면'과 만나는 점 = target 의 (앞, 오른쪽) [m]
       (기존 geolocation.py 와 같은 원리. h 는 하방 LiDAR/태그/기압계 고도)
       ★ target = 라바콘 (2026-10 확정). 서 있는 물체라 박스 '중심'은 공중(높이 절반)에 있음
         → 위치 계산은 박스 '아래쪽 가운데'(바닥에 닿는 점) 사용
         → 그 점은 밑면의 '드론 쪽 가장자리'라서 밑면 반지름만큼 드론 반대쪽으로 밀어 밑면 중심으로 보정
         짐벌 조준은 계속 박스 중심 (라바콘 전체가 화면 가운데 오도록)

좌표 규칙 (프로젝트 공통): pan 기수 기준 오른쪽 +, tilt 수평 기준 아래 + [deg]
"""
import math
import numpy as np


def ray_level(u, v, K, pan_deg, tilt_deg):
    """픽셀 → 수평 좌표계 단위 방향 (앞, 오른쪽, 아래). 짐벌 롤은 0 (Lock 모드에서 수평 유지)"""
    x, y, z = np.linalg.inv(K) @ np.array([u, v, 1.0])
    f, r, d = z, x, y                                   # 카메라(x오, y아, z앞) → (앞, 오, 아래)
    th, ps = math.radians(tilt_deg), math.radians(pan_deg)
    f2 = f * math.cos(th) - d * math.sin(th)            # 아래로 tilt 만큼 숙임
    d2 = f * math.sin(th) + d * math.cos(th)
    f3 = f2 * math.cos(ps) - r * math.sin(ps)           # 오른쪽으로 pan 만큼 돌림
    r3 = f2 * math.sin(ps) + r * math.cos(ps)
    n = math.sqrt(f3 * f3 + r3 * r3 + d2 * d2)
    return np.array([f3, r3, d2]) / n


def project_level(f, r, d, K, pan_deg, tilt_deg):
    """ray_level 의 반대: 수평 좌표 (앞, 오른쪽, 아래) 점 → 짐벌 카메라 픽셀 (u, v). 카메라 뒤면 None"""
    ps, th = math.radians(pan_deg), math.radians(tilt_deg)
    f2 = f * math.cos(ps) + r * math.sin(ps); r2 = -f * math.sin(ps) + r * math.cos(ps)
    f1 = f2 * math.cos(th) + d * math.sin(th); d1 = -f2 * math.sin(th) + d * math.cos(th)
    if f1 <= 0.1:
        return None
    return K[0, 0] * r2 / f1 + K[0, 2], K[1, 1] * d1 / f1 + K[1, 2]


def aim_angles(target_w, drone_xy, yaw, h, obj_h=0.35):
    """기억한 target world 위치를 보려면 필요한 짐벌 (pan, tilt) [deg] — 기수 기준"""
    dv = np.asarray(target_w) - np.asarray(drone_xy)
    c, s = math.cos(yaw), math.sin(yaw)
    f, r = c * dv[0] + s * dv[1], -s * dv[0] + c * dv[1]
    return math.degrees(math.atan2(r, f)), math.degrees(math.atan2(h - obj_h, math.hypot(f, r)))


def ground_point(ray, h_agl):
    """광선이 고도 h 아래 평지와 만나는 점 (앞, 오른쪽) [m]. 수평선 위를 보면 None"""
    if ray[2] <= 0.02:
        return None
    s = h_agl / ray[2]
    return np.array([ray[0] * s, ray[1] * s])


class TargetTracker:
    def __init__(self, gimbal, K, latency=0.2, deadband_deg=0.3, lost_timeout=1.5,
                 search_tilt=60.0, base_radius=0.19):
        """
        gimbal       : SiyiGimbal (set_angles, angles, angles_at)
        K            : 짐벌 카메라 내부행렬 (1배 줌, 캘리브레이션 값)
        latency      : 영상 지연 [s] — 실물에서 측정해서 넣을 것 (A8 mini RTSP 는 대략 0.2초 안팎)
        deadband_deg : 이보다 작은 오차는 명령 안 보냄 (불필요한 떨림 방지)
        """
        self.g = gimbal
        self.K = np.asarray(K, float)
        self.latency = latency
        self.deadband = deadband_deg
        self.lost_timeout = lost_timeout
        self.search_tilt = search_tilt
        self.t_seen = None
        self.last_cmd = None
        self.base_radius = base_radius     # 라바콘 밑면 반지름 [m] (높이 70cm 콘 밑판 약 38cm → 0.19)

    def update(self, det, t_arrival, yaw_now, yaw_at, h_agl=None):
        """
        det      : YoloTarget 출력 dict {"center": (u,v), "ground": (u,v), ...}
                   또는 (u, v) 하나 (중심 = 바닥점으로 취급). 못 찾았으면 None
        t_arrival: 프레임 도착 시각 (time.time())
        yaw_now  : 지금 기체 yaw [rad]
        yaw_at   : 함수 yaw_at(t) → 시각 t 의 기체 yaw [rad] (자세 기록 보간)
        h_agl    : 지면까지 고도 [m] (없으면 위치 계산 생략)
        반환 dict:
          state       'TRACK' / 'HOLD'(잠깐 놓침, 각도 유지) / 'LOST'
          t_capture   프레임이 찍힌 시각
          rel         target 의 (앞, 오른쪽) [m] — t_capture 순간, 그때의 기수 기준
          yaw_capture t_capture 순간의 기체 yaw (world 변환용)
          err_deg     화면 중앙에서 벗어난 각도
        """
        out = {"state": "LOST", "rel": None, "t_capture": None, "yaw_capture": None, "err_deg": None}
        if det is None:
            if self.t_seen is not None and t_arrival - self.t_seen < self.lost_timeout:
                out["state"] = "HOLD"
            return out

        t_cap = t_arrival - self.latency
        ang = self.g.angles_at(t_cap)
        if ang is None:
            return out
        pan_c, tilt_c = ang
        center, gnd = (det["center"], det["ground"]) if isinstance(det, dict) else (det, det)
        ray = ray_level(center[0], center[1], self.K, pan_c, tilt_c)          # 조준용: 박스 중심

        # 목표 짐벌각: 이 방향이 화면 중앙에 오도록
        pan_des_cap = math.degrees(math.atan2(ray[1], ray[0]))
        tilt_des = math.degrees(math.atan2(ray[2], math.hypot(ray[0], ray[1])))
        yaw_cap = yaw_at(t_cap)
        dyaw = math.degrees((yaw_now - yaw_cap + math.pi) % (2 * math.pi) - math.pi)
        pan_des = pan_des_cap - dyaw                    # 기체가 오른쪽으로 돈 만큼 짐벌은 왼쪽으로
        err = math.hypot(pan_des_cap - pan_c, tilt_des - tilt_c)

        if self.last_cmd is None or math.hypot(pan_des - self.last_cmd[0], tilt_des - self.last_cmd[1]) > self.deadband:
            self.last_cmd = self.g.set_angles(pan_des, tilt_des)

        self.t_seen = t_arrival
        out.update(state="TRACK", t_capture=t_cap, yaw_capture=yaw_cap, err_deg=err)
        if h_agl is not None:
            ray_g = ray_level(gnd[0], gnd[1], self.K, pan_c, tilt_c)          # 위치용: 박스 아래쪽 가운데
            gp = ground_point(ray_g, h_agl)
            if gp is not None and isinstance(det, dict) and self.base_radius:
                d = float(np.hypot(*gp))
                if d > 1e-6:
                    gp = gp * (1 + self.base_radius / d)                        # 밑면 반지름만큼 바깥쪽으로
            out["rel"] = gp
        return out


def to_world(drone_xy, yaw, rel):
    """기수 기준 (앞, 오른쪽) → world (북, 동)"""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(drone_xy) + np.array([c * rel[0] - s * rel[1], s * rel[0] + c * rel[1]])


def box_to_det(x1, y1, x2, y2, conf=1.0):
    """박스 → 추적기 입력: 중심(조준용) + 아래쪽 가운데(위치 계산용)"""
    return {"center": ((x1 + x2) / 2, (y1 + y2) / 2), "ground": ((x1 + x2) / 2, y2),
            "box": (x1, y1, x2, y2), "conf": conf}


class YoloTarget:
    """
    YOLO 라바콘(target) 검출기. ultralytics 가 설치된 Jetson 에서 사용
      det = YoloTarget("best.engine", "cone")   # 또는 best.pt (cone_detector_v2)
      d = det(frame)    # 가장 신뢰도 높은 박스 → {"center", "ground", "box", "conf"} 또는 None
    """

    def __init__(self, model_path, cls_name="cone", conf=0.4):
        from ultralytics import YOLO
        self.model = YOLO(model_path)
        self.cls_name = cls_name
        self.conf = conf

    def all(self, frame):
        """모든 라바콘 박스, 신뢰도 높은 순 (FusedDetector 가 로버 자리 박스를 걸러낼 때 사용)"""
        r = self.model(frame, conf=self.conf, verbose=False)[0]
        out = [box_to_det(*b.xyxy[0].tolist(), conf=float(b.conf)) for b in r.boxes
               if not self.cls_name or r.names[int(b.cls)] == self.cls_name]
        return sorted(out, key=lambda d: -d["conf"])

    def __call__(self, frame):
        r = self.model(frame, conf=self.conf, verbose=False)[0]
        best = None
        for b in r.boxes:
            name = r.names[int(b.cls)]
            if self.cls_name and name != self.cls_name:
                continue
            c = float(b.conf)
            if best is None or c > best[0]:
                best = (c, box_to_det(*b.xyxy[0].tolist(), conf=c))
        return None if best is None else best[1]
