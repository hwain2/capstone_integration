"""
실기체용 통합 메인 루프 v2 — PX4 (Holybro X500 V2) + Jetson

  하방 카메라 프레임 ─┬─ AprilTag 검출 → 로버 상대위치 ─┐
                      └─ 비주얼 오도메트리(VO) → 드론 위치 ┼→ RoverTracker(TRACK/PREDICT/SEARCH/WAIT)
  PX4 자세(ATTITUDE)·기압고도, 하방 LiDAR(TF02-Pro, Jetson UART 직결) ─┘   │
                                                                    ▼
                                         OFFBOARD 속도명령 (기수기준 vx, vy, vz, yaw_rate)
  + VO 결과를 PX4 에 ODOMETRY 로 보냄 → EKF2 가 GPS 대신 이걸로 위치·속도를 추정
    (PX4 파라미터: EKF2_EV_CTRL 수평위치+속도 사용, EKF2_HGT_REF = 기압계 권장 — 장애물 위에서 LiDAR 고도는 튐)
  + TF02-Pro 거리를 PX4 에 DISTANCE_SENSOR 로 보냄 → PX4 착지 판정·LAND 저속 하강·EKF2_RNG_CTRL=1 저고도 높이 보조
    (실기체: EKF2_RNG_CTRL=1, EKF2_MIN_RNG = 착지 상태 TF02 값, EKF2_RNG_POS_* = TF02 장착 위치)

  안전
    - 이륙/착륙은 조종사. OFFBOARD 로 전환해야만 스크립트가 제어. 조종기로 모드만 바꾸면 즉시 회수
    - --auto: 스크립트가 OFFBOARD 전환·시동·이륙, 로버 도착 신호 --land-after 초 뒤 하강·PX4 LAND (auto_flight.py).
      조종기로 모드를 바꾸면 그 뒤로는 손 떼고 다시 잡지 않음
    - PX4 는 OFFBOARD 진입 전부터 setpoint 가 계속 들어와야 함 → 루프는 항상 명령을 보냄 (수동모드 중엔 0)
    - 실기 전에 반드시 PX4 SITL(Gazebo)에서 먼저 돌려볼 것

  주의: 실기체/SITL 에서 아직 검증 안 된 코드. 특히 ODOMETRY 프레임 설정과 카메라 장착 방향은 SITL 에서 확인 필요
"""
import argparse
import math
import os
import time

import cv2
import numpy as np

from vision_odometry import DownwardVO, make_R_wc, MOUNTS, load_body_mask
from rover_tracker import RoverTracker, body_to_world
from tf02_reader import TF02Reader
from camera_jetson import gst_pipeline, usb_pipeline, open_camera

CONFIG = dict(
    # 하방 카메라: Raspberry Pi Camera Module 3 표준 (IMX708, CSI 'CAM1' 포트). 설치는 CAMERA_SETUP.md
    #   2304x1296(전체 화각) 으로 받아 GPU 에서 1152x648 흑백으로 축소. ※ 캘리브레이션도 1152x648 로 할 것
    down_cam_mount="top_forward",     # 2026-12-03 젯슨 1호기 USB 카메라 실측: 기수 아래 물건이 화면 위쪽에 보임 → 화면 위쪽 = 기수 (이전 "right_forward"). vision_odometry.MOUNTS 참고
    # 2026-12-03 젯슨 1호기: CSI 카메라 없음 → USB Arducam 1080P Low Light (UC684) MJPEG 1920x1080@30 → 1280x720 흑백 (camera_jetson.usb_pipeline 설명 참고). ※ 캘리브레이션도 1280x720
    camera_source=usb_pipeline(width=1280, height=720, fps=30),
    # camera_source=gst_pipeline(sensor_id=0, cap_w=2304, cap_h=1296, fps=30, out_w=1152, out_h=648),  # CSI(IMX708) 쓸 때
    calib_file="camera_calib.yaml",
    tag_family=cv2.aruco.DICT_5X5_50,   # 2026-12-03: 실제 로버 태그 = ArUco 5x5 ID 0 (이전 DICT_APRILTAG_36h11). 착륙 마커(pad_id)도 같은 사전
    tag_id=0,
    tag_size=0.20,            # [m] 검은 테두리 바깥 한 변. 2026-12-03 실제 로버 태그 실측 20x20 cm (이전 0.30: 시뮬레이션상 15m 탐색 고도엔 30cm 권장)
    # 2026-12-03 실기체: 20 cm 마커가 1.04 m 에서 190 px → 8 m 면 25 px(한 칸 3.5 px)로 인식 불안정 → 4 m (약 50 px, 바닥 폭 5.2 m)
    #   이전 값 8.0 / 15.0 은 시뮬(30 cm 태그) 기준. 마커를 키우면 --track-alt/--search-alt 로 올릴 것
    track_alt=4.0,            # 추종 고도 [m] (이전 8.0)
    search_alt=5.0,           # 놓쳤을 때 상승 고도 [m] (이전 15.0: 20 cm 마커는 15 m 에서 13 px → 오히려 못 찾음)
    follow_dist=0.0,          # 로버(태그) 바로 위에 정지 (2026-11-06, 이전 1.5 m = 로버에서 1.5 m 떨어져 추종)
    rover_under_r=0.5,        # 태그가 수평으로 이 거리 + 0.03×고도 안이면 TF02 가 로버 윗면을 잰다고 봄 [m] (판 반폭 0.28 + 장착 여유)
    max_speed=2.0,
    rate_hz=20,
    vo_width=640,             # VO 는 저해상도로 (Jetson 부하 ↓). 태그 검출은 원본 해상도
    lidar_port="/dev/ttyUSB0",  # TF02-Pro (USB-UART 변환기). PX4 가 /dev/ttyTHS1 을 쓰므로 겹치지 않게
    lidar_max_age=0.2,        # 이보다 오래된 LiDAR 값은 안 씀 [s]
    vo_min_points=15,         # VO 추적점이 이보다 적으면 PX4 에 위치를 보내지 않음
    tag_height=0.3,           # 로버 태그 면의 지면 위 높이 [m] (태그로 고도 추정할 때 더해줌) ← 실측값으로
    tag_yaw_offset=-math.pi / 2,  # [rad] 로버 기수 = 태그 x축 방향 + 이 값 (하방 영상 기준). Gazebo 로버 모델에서 잰 값
                                  # (jcal_1: 오프셋 0 일 때 태그 기수 − 참 기수 = +90°, 로버 방향과 상관없이 일정).
                                  # 실물은 태그를 붙인 방향에 따라 다름 ← 실측 (README 하드웨어 확인 목록)
    vo_body_mask="masks/down_body_mask.png",  # VO 에서 뺄 드론 몸체 영역 (2026-12-03, 프롭 없이 촬영). "" = 안 씀
    vo_exclude_m=0.9,         # VO 특징점에서 뺄 로버 영역 (태그 중심에서 반폭) [m]
    # 착륙 마커 (2026-11-15): 라바콘 밑면 가장자리에서 0.5 m 옆 바닥에 출력해 둔 AprilTag. --pad-land 일 때 그 위에 착륙
    pad_id=1,
    pad_size=0.40,            # [m] 검은 테두리 한 변 ← 실제 출력 크기로
)


def pick_height(lidar_rng, tag_down, baro_alt, R_wc, cfg, last, st=None, rover_under=False):
    """
    VO 스케일용 '바닥까지 거리(광축 방향)' 를 고름. 우선순위:
      1) TF02-Pro LiDAR (가장 정확)
      2) 로버 태그가 보이면 태그까지 수직거리 + 태그 높이
      3) 기압계 고도 (0.5~1m 오차 → VO 이동거리 6~12% 오차 감수)
      4) 셋 다 없으면 마지막 값 유지
    rover_under: 로버가 LiDAR 바로 아래 (로버 위 정지 추종) → LiDAR 가 지면이 아니라 로버 윗면(tag_height 위)을 잴 수 있음.
                 기압계로 '로버를 맞혔나'만 판별하고, 맞혔으면 LiDAR + tag_height (실측 상수라 흐르지 않음).
                 (이전: 기압계 기대값을 그대로 씀 → 로버 위에 오래 있으면 기압 흐름이 VO 높이로 들어감, Gazebo above_rec 최대 12%)
    반환: (거리[m], 출처 문자열)
    """
    cz = max(0.3, R_wc[2, 2])                         # 광축이 수직에서 기운 정도 (수직 높이 ↔ 광축 거리 변환)
    if rover_under and lidar_rng is not None:
        v = lidar_rng * cz
        hit = True                                               # 판별할 기압 정보가 없으면 '맞혔다' 쪽 (로버가 바로 아래)
        if st is not None and baro_alt is not None and "off" in st:
            exp = baro_alt - st["off"]                           # 기압으로 본 지면 높이 (판별용으로만)
            hit = abs((v + cfg["tag_height"]) - exp) < abs(v - exp)
        if hit:
            return lidar_rng + cfg["tag_height"] / cz, "lidar+rover"   # off 는 갱신 안 함 (로버 윗면 값이 섞이지 않게)
        return lidar_rng, "lidar(rover-miss)"
    if lidar_rng is not None and st is not None and baro_alt is not None:
        # LiDAR 가 장애물(캐노피 지붕 등)을 맞혔는지 기압계로 확인: 평소에 (기압고도 − LiDAR 수직높이) 를 기억해 두고,
        # LiDAR 가 기대값보다 0.5 m / 10% 넘게 짧으면 '아래에 장애물' → 기압계로 계산한 지면 높이를 씀
        # (Gazebo: 지붕 위에서 LiDAR 7.3 m / 실제 10 m → VO 누적오차 2.5% → 6.7%)
        v = lidar_rng * cz
        if "off" in st:
            exp = baro_alt - st["off"]
            if exp > 0.5 and v < exp - max(0.5, 0.1 * exp):
                return exp / cz, "baro(obst)"
            st["off"] = 0.98 * st["off"] + 0.02 * (baro_alt - v)
        elif v > 1.0:
            st["off"] = baro_alt - v
    if lidar_rng is not None:
        return lidar_rng, "lidar"
    if st is not None and baro_alt is not None:
        # 하방 LiDAR 없음 (2026-11-14): 기압 고도 + 태그 보정. 태그가 보이는 동안 (기압 − 태그 높이) 차이를 천천히 기억
        # (프레임당 0.05 → 20 Hz 에서 시정수 약 1 s), 높이는 '기압 − 차이'. 태그 한 프레임 값은 12 m 에서 ±1 m 튀고,
        # 태그↔기압 출처가 프레임마다 바뀌면 높이가 계단처럼 뛰어 VO 이동량이 튐 (Gazebo diag_8). 기압의 느린 흐름은 태그가 잡음
        if tag_down is not None:
            r = (baro_alt - (tag_down + cfg["tag_height"])) - st.get("boff", 0.0)
            if "boff" not in st:
                st["boff"] = r
            elif abs(r) < 3.0:                                   # 태그 오검출·자세 튐은 무시
                st["boff"] += 0.05 * r
        if "boff" in st:
            return max(baro_alt - st["boff"], 0.1) / cz, "baro+tag"
    if tag_down is not None:
        return (tag_down + cfg["tag_height"]) / cz, "tag"
    if baro_alt is not None:
        # 0.5 m 아래도 기압 사용 (0.1 m 하한). 예전엔 '마지막 값 유지' → 하방 LiDAR 없을 때 하강 중 2.7~3.2 m 에서 멈춰
        # PX4 LAND 로 못 넘어가고 OFFBOARD 하강 그대로 땅에 닿음 (Gazebo nolid_1·9, 2026-11-14)
        return max(baro_alt, 0.1) / cz, "baro"
    return last, "last"



class TagDetectorDown:
    def __init__(self, cfg):
        fs = cv2.FileStorage(cfg["calib_file"], cv2.FILE_STORAGE_READ)
        self.K = fs.getNode("camera_matrix").mat(); self.dist = fs.getNode("dist_coeffs").mat()
        fs.release()
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.adaptiveThreshWinSizeMax = 53   # 2026-12-03 USB 카메라 실측: 기본 23 → 인식률 17%, 53 → 95% (태그 칸이 크게 보일 때 필요)
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cfg["tag_family"]), p)
        s = cfg["tag_size"] / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        self.tag_id = cfg["tag_id"]
        q = cfg.get("pad_size", 0.40) / 2
        self.pad_obj = np.array([[-q, q, 0], [q, q, 0], [q, -q, 0], [-q, -q, 0]], np.float32)
        self.pad_id = cfg.get("pad_id", 1)
        self.pad = None                # 이번 프레임 착륙 마커 카메라좌표 중심 [m] (안 보이면 None)
        self.tag_R = None              # 이번 프레임 로버 태그 회전 (카메라 좌표, 3×3) — 로버 기수용 (팀 약속 형식, 2026-11-23)

    def detect(self, gray):
        """반환: (카메라좌표 로버 태그중심 [m], 태그 코너 픽셀) 또는 (None, None). 착륙 마커는 self.pad 에"""
        self.pad = None; self.tag_R = None
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return None, None
        res = (None, None)
        for c, i in zip(corners, ids.flatten()):
            if i == self.tag_id and res[1] is None:
                ok, r, t = cv2.solvePnP(self.obj, c.reshape(4, 2), self.K, self.dist,
                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
                res = ((t.flatten() if ok else None), c.reshape(4, 2))
                if ok:
                    self.tag_R = cv2.Rodrigues(r)[0]
            elif i == self.pad_id and self.pad is None:
                ok, _, t = cv2.solvePnP(self.pad_obj, c.reshape(4, 2), self.K, self.dist,
                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
                self.pad = t.flatten() if ok else None
        return res


class PX4Link:
    def __init__(self, conn, baud):
        from pymavlink import mavutil
        self.mu = mavutil
        self.m = mavutil.mavlink_connection(conn, baud=baud)
        self.m.wait_heartbeat()
        print(f"PX4 연결: sys {self.m.target_system}")
        # BATTERY_STATUS 1 Hz 요청 (PX4 링크 모드에 따라 기본 스트림에 없을 수 있음)
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 147, 1e6, 0, 0, 0, 0, 0)
        # SCALED_PRESSURE(29) 20 Hz: 기압 원시값 (착지 확인용. ALTITUDE 는 EKF 값이라 착지 뒤에도 하강 중으로 나옴)
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 29, 5e4, 0, 0, 0, 0, 0)
        self.p0 = None                 # 첫 기압 [hPa]
        self.baro_raw = None           # 첫 기압 기준 기압 고도 [m]
        self.battery = None            # BATTERY_STATUS.charge_state (MAV_BATTERY_CHARGE_STATE: 1 OK, 2 LOW, 3 CRITICAL, 4 EMERGENCY)
        self.att = (0.0, 0.0, 0.0)
        self.range_down = None
        self.alt = None
        self.mode = ""
        self.armed = False
        # PX4 failsafe 중인지 (HEARTBEAT system_status == MAV_STATE_CRITICAL, PX4 HEARTBEAT.hpp: 시동 중 failsafe 면 CRITICAL).
        # 모드가 바뀐 이유 구분용: failsafe 가 바꿈 → auto_flight 가 OFFBOARD 를 되찾음, 지상국(QGC)에서 사람이 바꿈 → 따름
        self.failsafe = None
        self.boot_ms = None            # PX4 부팅 후 시각 (ATTITUDE) — 비행 기록과 PX4 ulog 시각 맞춤용
        self.last = {}                 # 메시지 종류별 최신 메시지 (디버깅·테스트용)

    def poll(self):
        """들어온 메시지 모두 읽어서 최신값 갱신"""
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            self.last[t] = msg
            if t == "ATTITUDE":
                self.att = (msg.roll, msg.pitch, msg.yaw)
                self.boot_ms = msg.time_boot_ms
            elif t == "DISTANCE_SENSOR" and msg.orientation == 25:        # 25 = 아래 방향
                self.range_down = msg.current_distance / 100.0
            elif t == "BATTERY_STATUS" and msg.id == 0:
                self.battery = msg.charge_state
            elif t == "SCALED_PRESSURE" and msg.press_abs > 0:
                self.p0 = msg.press_abs if self.p0 is None else self.p0
                self.baro_raw = 44330.0 * (1.0 - (msg.press_abs / self.p0) ** 0.1903)
            elif t == "ALTITUDE":
                self.alt = msg.altitude_relative                           # 이륙지점 기준 고도 (기압계 기반)
            elif t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system:
                self.mode = self.m.flightmode
                self.armed = bool(msg.base_mode & self.mu.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.failsafe = msg.system_status == self.mu.mavlink.MAV_STATE_CRITICAL

    def command(self, act):
        """auto_flight 요청 실행: "offboard" | "arm" | "land" """
        if act == "offboard":
            self.m.set_mode("OFFBOARD")
        elif act == "arm":
            self.m.arducopter_arm()
        elif act == "land":
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         self.mu.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
        elif act == "disarm":                    # 강제 시동 끄기 (param2 21196 = 착지 판정 무시). auto_flight 가 착지 확인 뒤에만 요청
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         self.mu.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)

    def send_distance(self, rng):
        """TF02-Pro 거리 [m] 를 PX4 하방 거리센서로 전달 (TF02 는 Jetson 직결이라 PX4 는 원래 모름).
        PX4 착지 판정(바닥 1 m 이내), LAND 마지막 저속 하강(MPC_LAND_CRWL), EKF2_RNG_CTRL=1 저고도 높이 보조에 쓰임.
        기울기 보정은 PX4 가 함 → 측정 거리 그대로. 범위 0.1~40 m (TF02-Pro)"""
        self.m.mav.distance_sensor_send(
            int(time.time() * 1000) & 0xFFFFFFFF, 10, 4000, int(round(rng * 100)),
            self.mu.mavlink.MAV_DISTANCE_SENSOR_LASER, 0, self.mu.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0)

    def send_velocity_body(self, vx, vy, vz, yaw_rate):
        mask = (1 | 2 | 4) | (64 | 128 | 256) | 1024
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            self.mu.mavlink.MAV_FRAME_BODY_NED, mask,
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)

    def send_vo(self, t_us, xy, vxy=None, reset_counter=0, z=0.0, std_xy=0.2):
        """
        VO 수평 위치를 외부 비전(EV)으로 PX4 에 전달. PX4 파라미터 EKF2_EV_CTRL=1 (수평 위치만 융합)

        SITL(PX4 v1.16) 에서 확인한 것:
          - x, y, z 가 '모두' 유효한 숫자여야 PX4 가 위치를 받아줌 (mavlink_receiver.cpp)
            → 예전 코드처럼 z 에 NaN 을 넣으면 위치 전체가 버려지고 GPS 없이 시동이 안 걸림 (실제로 재현됨)
            z 는 EKF2_EV_CTRL 에서 수직위치를 안 켰으니 융합엔 안 쓰임. 기압 고도를 넣어 둠
          - 프레임: LOCAL_NED / LOCAL_FRD 둘 다 동작 확인. VO 좌표가 PX4 yaw(북 기준)로 만든
            북/동 좌표라 의미상 맞는 LOCAL_NED 사용
          - 분산: NaN 이어도 PX4 가 파라미터(EKF2_EVP_NOISE)로 대체함. 여기선 std_xy 로 명시
        자세(q)·속도는 NaN = 사용 안 함
        """
        nan = float("nan")
        v = std_xy ** 2
        # 6x6 상삼각 21개: 대각 위치 = 0(x), 6(y), 11(z), 15/18/20 = 자세
        pose_cov = [0.0] * 21
        pose_cov[0] = pose_cov[6] = v
        pose_cov[11] = 100.0                   # z 는 안 믿음
        pose_cov[15] = pose_cov[18] = pose_cov[20] = nan
        self.m.mav.odometry_send(
            max(0, int(t_us)),                 # uint64: 음수면 struct.error 로 죽음
            self.mu.mavlink.MAV_FRAME_LOCAL_NED, self.mu.mavlink.MAV_FRAME_BODY_FRD,
            float(xy[0]), float(xy[1]), float(z), [nan, nan, nan, nan],
            nan, nan, nan, nan, nan, nan, pose_cov, [nan] * 21, reset_counter)


class _Tee:
    """화면 출력을 파일에도 (--log-dir console.txt)"""

    def __init__(self, *outs):
        self.outs = outs

    def write(self, s):
        for o in self.outs:
            o.write(s)

    def flush(self):
        for o in self.outs:
            o.flush()


class FlightLog:
    """--log-dir flight.csv: 매 주기 한 줄. 시각 맞춤 열: wall(Jetson 시계), px4_boot_ms(PX4 ulog 시각 = 부팅 후 ms),
    rover_ts(마지막으로 받은 로버 오도메트리의 로버 시계 → 로버 mission.jsonl 의 t 와 맞춤)"""
    COLS = ["t", "wall", "px4_boot_ms", "rover_ts", "mode", "armed", "auto_phase", "auto_act", "state", "pos_src",
            "x_n", "x_e", "vo_q", "vo_sent", "pos_reset", "h_auto", "rng_down", "h_src", "lidar", "baro", "roll", "pitch", "yaw",
            "tag_f", "tag_r", "rover_n", "rover_e", "odom_fresh", "rover_arrived", "cone_n", "cone_e",
            "cmd_vx", "cmd_vy", "cmd_vz", "cmd_yr", "loop_ms",
            # 2026-11-14: 영상 지연 자동 추정 (적용값, 추정값, 대비, 상태)
            "lat_used", "lat_est", "lat_q", "lat_st",
            # 2026-11-14: 로버에서 멀어지는 문제 조사용 — 추종기 명령(자동 비행 덮어쓰기 전), 덮어썼는지, VO 속도,
            #   추종기 피드포워드(로버 속도 추정, 기수 기준), 칼만필터 로버 속도(world)
            "trk_vx", "trk_vy", "auto_cmd", "vo_vn", "vo_ve", "ff_vx", "ff_vy", "kf_vn", "kf_ve",
            # 2026-11-14: VO 실패 이유 (vision_odometry.last_reason), 추적 성공 점 수, max_step 기준과의 차
            "vo_why", "vo_ntrk", "vo_step", "pad_n", "pad_e", "pad_h", "pad_st", "braw",
            # 2026-11-23: 로버 기수 (태그 방향, 드론 기수 기준 / world), 마지막 송신 target (로버 앞, 왼쪽)
            "rover_hdg_b", "rover_hdg_w", "tx_x", "tx_y"]

    def __init__(self, path):
        import csv
        self.fp = open(path, "w", newline="", buffering=1, encoding="utf-8")      # 줄 단위로 바로 씀 (중간에 꺼져도 남음)
        self.w = csv.writer(self.fp)
        self.w.writerow(self.COLS)

    def row(self, **v):
        f = lambda x: "" if x is None else (f"{x:.4f}" if isinstance(x, float) else x)
        self.w.writerow([f(v.get(c)) for c in self.COLS])

    def close(self):
        self.fp.close()


def main(argv=None, down_source=None, att_fn=None, gimbal=None, gimbal_source=None,
         detector=None, K_gimbal=None, stop_after=None, on_target=None, viz_hook=None, worker_out=None,
         lidar_gimbal=None, tf03=None):
    """
    argv 등 인자는 테스트용 주입 (평소엔 비워 두고 명령줄 옵션으로 실행)
      down_source / gimbal_source : read() → (ok, frame) 인 영상 소스
      att_fn  : (roll, pitch, yaw) 를 주는 함수 (PX4 없이 dry-run 할 때)
      gimbal  : SiyiGimbal,  detector : frame → (u, v) 또는 None
    """
    ap = argparse.ArgumentParser()
    ap.add_argument("--conn", default="/dev/ttyTHS1")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--video", help="카메라 대신 녹화 영상 파일로 테스트 (영상 시간 기준으로 계산, 끝나면 종료)")
    ap.add_argument("--lidar-port", default=CONFIG["lidar_port"])
    ap.add_argument("--no-lidar", action="store_true", help="LiDAR 없이 실행 (태그/기압계 고도로 대체)")
    ap.add_argument("--pad-land", action="store_true",
                    help="--auto: 라바콘 옆 바닥 착륙 마커(AprilTag pad_id) 위에 착륙. 못 찾으면 예전 방식")
    # 짐벌 LiDAR ROI 스캔 (roi_scan.py): 라바콘 확정 → 상자 주변 N×M 스캔 → 라바콘 위치를 로버에 보냄
    ap.add_argument("--lidar-scan", action="store_true", help="짐벌 LiDAR(TF03 + 2축 짐벌) ROI 스캔 켜기")
    ap.add_argument("--down-cone-fix", action="store_true",
                    help="로버가 라바콘 근처에서 멈추면 하방 영상 YOLO 로 로버→라바콘 정밀 측정·전송 (down_cone.py, README 0-2)")
    ap.add_argument("--down-yolo", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "models",
                                                        "cone_detector_v3_roverneg.pt"), help="--down-cone-fix 하방 영상 YOLO")
    ap.add_argument("--lidar-sweep", type=float, default=40.0,
                    help="짐벌 LiDAR 연속 스윕 속도 [deg/s] (0 = 점마다 멈춤, TF03 100 Hz 전제)")
    ap.add_argument("--bgc-port", default="/dev/ttyUSB1", help="라이다 짐벌 BGC 시리얼 (★ 실물 미검증)")
    ap.add_argument("--tf03-port", default="/dev/ttyUSB2", help="TF03 시리얼 (★ 실물 미검증)")
    # target 측정 (짐벌 + YOLO)
    ap.add_argument("--target", action="store_true", help="짐벌 카메라로 target(라바콘) 측정 켜기")
    ap.add_argument("--gimbal-ip", default="192.168.144.25")
    ap.add_argument("--gimbal-rtsp", default="rtsp://192.168.144.25:8554/main.264")
    ap.add_argument("--gimbal-calib", default="gimbal_calib.yaml", help="짐벌 카메라 캘리브레이션 (camera_matrix)")
    ap.add_argument("--yolo", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "cone_detector_v2.pt"),
                    help="YOLO 가중치. 기본 = 찬희 cone_detector_v2 best.pt. Jetson 에선 TensorRT .engine 으로 변환 권장")
    ap.add_argument("--yolo-conf", type=float, default=0.25, help="결합 모드에서 YOLO 박스 최소 신뢰도")
    ap.add_argument("--target-class", default="cone", help="YOLO 클래스 이름. target = 라바콘 (cone_detector_v2 의 클래스 'cone')")
    ap.add_argument("--cone-radius", type=float, default=0.19, help="라바콘 밑면 반지름 [m] (위치 보정용) ← 실측값으로")
    ap.add_argument("--detector", choices=["fused", "yolo", "color"], default="fused",
                    help="라바콘 검출: fused = YOLO + 주황 검출기 결합 (기본)")
    ap.add_argument("--latency", type=float, default=0.2, help="짐벌 영상 지연 [s] — 실측값으로")
    ap.add_argument("--no-auto-latency", action="store_true",
                    help="영상 지연 자동 추정 끄기 (기본: 켜짐 — --latency 에서 시작해 비행 중 스스로 맞춤, latency_estimator.py)")
    ap.add_argument("--pos-from-rover", action="store_true",
                    help="로버 태그가 보이고 로버 오도메트리가 오면 드론 위치를 로버 기준으로 계산 (VO 대신, --rover-odom-port 필요)")
    ap.add_argument("--indoor-test", action="store_true",
                    help="실내 시험 1회용 (2026-12-03): 추종 고도 1 m, 놓쳐도 상승·나선 탐색 없이 제자리. CONFIG 는 안 바뀜")
    ap.add_argument("--lost-mode", choices=["predict", "hold"], default="hold",
                    help="로버 태그를 놓쳤을 때: predict = 예측 위치를 따라감(PREDICT→SEARCH→WAIT), hold = 제자리 정지 비행 후 상승해 기다림")
    ap.add_argument("--cone-hsv", choices=["real", "sim"], default="real",
                    help="주황 검출기 색 범위: real = 실제 라바콘 사진으로 맞춘 값 (detectors.REAL_CONE_HSV), sim = 팀 합성 영상용")
    ap.add_argument("--rover-odom-port", type=int, default=None,
                    help="로버가 보내는 오도메트리를 받을 UDP 포트 (예: 47002). 있으면 로버가 가려져도 위치를 앎")
    ap.add_argument("--rover-link", default=None, metavar="LINK",
                    help="라바콘 위치(로버 기준 상대위치)를 로버로 전송. 실기체 광통신: serial:/dev/ttyUSB0:115200 "
                         "(송신 ESP32, 단방향), 시뮬: 192.168.0.20:47000 (UDP). rover_link.py 참고")
    ap.add_argument("--arrive-by", choices=["auto", "odom", "camera"], default="auto",
                    help="--auto 착륙 시작 조건(로버 도착) 판단: odom = 로버가 보내는 arrived (UDP 양방향, 시뮬), "
                         "camera = 하방 카메라로 로버가 라바콘 옆에 멈춘 것 확인 (광통신 단방향). auto = --rover-odom-port 있으면 odom, 없으면 camera")
    ap.add_argument("--auto", action="store_true",
                    help="자동 이륙·착륙: 지상에서 OFFBOARD 전환·시동·이륙, 로버 도착(--arrive-by) 뒤 하강·LAND")
    ap.add_argument("--land-after", type=float, default=10.0, help="--auto: 로버 도착 신호가 이 시간 [s] 계속되면 착륙 시작")
    ap.add_argument("--mission-timeout", type=float, default=240.0,
                    help="--auto: 이륙 뒤 이 시간 [s] 안에 로버 도착이 없으면 착륙 (광통신 끊김·로버 고장 대비). 배터리에 맞출 것")
    ap.add_argument("--touch-h", type=float, default=0.15,
                    help="--auto: LiDAR 수직높이가 이 값 [m] 이하 1 s + 기압 1 m 하강이면 착지로 보고 강제 시동 끄기. 실기체 = 착지 상태 TF02 값 + 0.05")
    # 화면 확인
    ap.add_argument("--show", action="store_true", help="카메라 화면 + 인식 결과 + 지도를 창으로 실시간 표시")
    ap.add_argument("--record", default=None, help="같은 화면을 mp4 로 녹화 (예: run.mp4)")
    ap.add_argument("--record-lowalt", default=None, metavar="NPZ",
                    help="높이 2.5 m 아래 VO 입력 영상(축소본)·높이·자세·VO 위치를 npz 로 저장 (최대 600장). 실제 바닥 저고도 VO 확인용")
    ap.add_argument("--track-alt", type=float, default=None, help=f"추종 고도 [m] (기본 CONFIG {CONFIG['track_alt']})")
    ap.add_argument("--search-alt", type=float, default=None,
                    help=f"마커 놓쳤을 때 상승 고도 [m] (기본 CONFIG {CONFIG['search_alt']}). 0 = 상승 안 함")
    ap.add_argument("--gcs-port", type=int, default=None, metavar="PORT",
                    help="웹 지상국 켜기 (예: 8080). 브라우저로 http://<젯슨IP>:PORT — 하방 영상·마커 인식·비행 상태 (보기 전용)")
    ap.add_argument("--gcs-bind", default="0.0.0.0", help="지상국 접속 허용 범위: 0.0.0.0 = 다른 기기, 127.0.0.1 = 젯슨만")
    ap.add_argument("--gcs-fps", type=float, default=10.0, help="지상국 화면 최대 fps (Jetson 부하 ↓ 위해 낮게)")
    ap.add_argument("--log-dir", default=None, metavar="DIR",
                    help="비행 기록 폴더: flight.csv(매 주기), console.txt(화면 출력), meta.json(옵션·설정), lowalt.npz(--record-lowalt 기본). "
                         "화면 녹화는 Jetson 부하가 커서 따로 --record DIR/run.mp4. 비행 뒤 field/날짜_flightN/ 으로 복사 (README '실비행 기록')")
    a = ap.parse_args(argv)
    cfg = dict(CONFIG)
    if a.indoor_test:
        cfg.update(track_alt=1.0, search_alt=None)         # search_alt=None → 놓쳐도 상승 안 함 (추종 고도 유지)
        print("[실내 시험 모드] 추종 고도 1.0 m, 놓치면 상승·탐색 없이 제자리")
    if a.track_alt is not None:
        cfg["track_alt"] = a.track_alt
    if a.search_alt is not None:
        cfg["search_alt"] = a.search_alt if a.search_alt > 0 else None
    if cfg["search_alt"] is not None and cfg["search_alt"] < cfg["track_alt"]:
        cfg["search_alt"] = cfg["track_alt"]          # 놓쳤는데 내려가는 일 없게
    up = "상승 없음" if cfg["search_alt"] is None else f"{cfg['search_alt']:.1f} m 로 상승"
    print(f"추종 고도 {cfg['track_alt']:.1f} m, 마커 놓치면 {up}")
    flog = None
    if a.log_dir:
        import json, sys
        os.makedirs(a.log_dir, exist_ok=True)
        a.record_lowalt = a.record_lowalt or os.path.join(a.log_dir, "lowalt.npz")
        console = open(os.path.join(a.log_dir, "console.txt"), "a", buffering=1, encoding="utf-8")
        sys.stdout = _Tee(sys.stdout, console); sys.stderr = _Tee(sys.stderr, console)
        with open(os.path.join(a.log_dir, "meta.json"), "w", encoding="utf-8") as fp:
            json.dump({"start_wall": time.time(), "argv": argv if argv is not None else sys.argv[1:], "args": vars(a),
                       "config": {k: v for k, v in cfg.items() if isinstance(v, (int, float, str, bool))}}, fp, ensure_ascii=False, indent=1)
        flog = FlightLog(os.path.join(a.log_dir, "flight.csv"))
        print(f"비행 기록: {a.log_dir}")

    det = TagDetectorDown(cfg)
    gcs = None
    if a.gcs_port:
        # 지상국: 그리기·압축은 자기 스레드에서. 실패해도 비행 코드는 계속 (지상국 없이)
        try:
            from ground_station import Station, start_server
            gcs = Station(cfg, det, max_fps=a.gcs_fps, show_rejected=False)
            _, gcs_urls = start_server(gcs, a.gcs_port, a.gcs_bind)
            print("지상국: " + "  ".join(gcs_urls))
        except Exception as e:
            gcs = None
            print(f"[경고] 지상국 시작 실패 ({e}) → 지상국 없이 계속")
    cap = down_source if down_source is not None else open_camera(a.video or cfg["camera_source"])
    vid_fps = cap.get(cv2.CAP_PROP_FPS) if a.video else None
    n_frame = 0
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError("카메라 프레임을 못 읽음")
    scale = cfg["vo_width"] / frame.shape[1]
    K_vo = det.K.copy(); K_vo[:2] *= scale                                  # 축소 영상용 내부행렬
    vo = DownwardVO(K_vo, dist=det.dist, body_mask=load_body_mask(cfg["vo_body_mask"]))  # 왜곡 보정 + 몸체 마스크 (2026-12-03)
    lowalt = ([], []) if a.record_lowalt else None      # --record-lowalt: (영상, meta)
    trk = RoverTracker(follow_dist=cfg["follow_dist"], max_speed=cfg["max_speed"],
                       track_alt=cfg["track_alt"], search_alt=cfg["search_alt"],
                       long_axis="forward" if cfg["down_cam_mount"] == "right_forward" else "right",
                       lost_mode=a.lost_mode)
    if a.indoor_test:                                      # 실내 시험 1회용: 태그 놓쳐도 나선 탐색 안 하고 계속 제자리
        trk.hold_timeout = float("inf")
        trk.never_seen_wait = float("inf")
    px4 = None if a.dry_run else PX4Link(a.conn, a.baud)
    lidar = None
    if not a.no_lidar:
        try:
            lidar = TF02Reader(a.lidar_port).start()
            print(f"TF02-Pro 연결: {a.lidar_port}")
        except Exception as e:
            print(f"[경고] LiDAR 연결 실패 ({e}) → 태그/기압계 고도로 대체")
    # 시작 높이: 하방 LiDAR 없으면 땅(0.1 m)으로 둠. track_alt(8 m) 로 두면 지상 위치 고정(low_hold) 예외가 꺼져
    # VO 점 부족으로 시동을 못 하고(nolid 6/10), 시동해도 TAKEOFF 를 건너뜀 (2026-11-14)
    rng_down, h_src = (0.1 if a.no_lidar else cfg["track_alt"]), "init"
    height_state = {}                     # pick_height: 기압고도 − LiDAR 차이 기억 (장애물 위 LiDAR 걸러내기)
    rover_anchor = None                   # --pos-from-rover: 드론 VO 좌표 − 로버 오도메트리 좌표
    pad_anchor = None                     # --pad-land: 착륙 마커 world 위치 (처음 보였을 때 VO 기준으로 고정)
    pos_reset = 0                         # PX4 ODOMETRY reset_counter (위치가 튈 때 증가)
    if a.pos_from_rover and not a.rover_odom_port:
        print("[경고] --pos-from-rover 는 로버 오도메트리(--rover-odom-port)가 있어야 함 → 꺼짐 (광통신 단방향)")
    arrive_by = a.arrive_by if a.arrive_by != "auto" else ("odom" if a.rover_odom_port else "camera")
    if arrive_by == "odom" and not a.rover_odom_port:
        raise SystemExit("--arrive-by odom 에는 --rover-odom-port 필요")
    cam_arrival = None
    if arrive_by == "camera":
        from auto_flight import CameraArrival
        cam_arrival = CameraArrival()
    if a.rover_odom_port:
        from rover_link import RoverOdomListener
        trk.odom = RoverOdomListener(a.rover_odom_port); trk.odom.start()
        print(f"로버 오도메트리 수신: UDP {a.rover_odom_port}")
    auto = None
    if a.auto and px4:
        from auto_flight import AutoFlight
        # TF02 없음: 하강 끝부분 높이가 실제보다 1~2 m 높게 남음 (nolidH 6번: 코드 3.4 m 일 때 1 m/s 로 착지)
        # → 느린 하강(0.5 m/s) 시작 높이를 3 → 5 m 로 올려 실제 2.8 m 이상에서 감속
        # LiDAR 없으면 LANDING 강제 시동 끄기 끔 (높이·기압 조건이 같은 센서 → 공중에서 끔, nolidI_3·4)
        auto = AutoFlight(cfg["track_alt"], land_after=a.land_after, touch_h=a.touch_h, mission_timeout=a.mission_timeout,
                          fast_h=5.0 if a.no_lidar else 3.0, force_disarm=not a.no_lidar, pad_land=a.pad_land)
        print(f"[자동] VO 가 {auto.ready_s:.0f}초 유효하면 OFFBOARD 전환·시동·이륙 — 프로펠러 주변 비울 것")

    # ---- target 측정 스레드 ----
    from target_worker import History, TargetWorker
    hist = History()
    worker = None
    link = None
    dfix = None
    if a.target or gimbal_source is not None:
        if gimbal is None:
            from siyi_gimbal import SiyiGimbal
            gimbal = SiyiGimbal(a.gimbal_ip)
        gimbal.set_mode("lock"); gimbal.start_attitude_stream(50)
        if K_gimbal is None:
            fs = cv2.FileStorage(a.gimbal_calib, cv2.FILE_STORAGE_READ)
            K_gimbal = fs.getNode("camera_matrix").mat(); fs.release()
        if detector is None:
            from target_tracker import YoloTarget
            from detectors import ColorConeDetector, FusedDetector
            from detectors import REAL_CONE_HSV, SIM_CONE_HSV
            hsv = REAL_CONE_HSV if a.cone_hsv == "real" else SIM_CONE_HSV
            if a.detector == "color":
                detector = ColorConeDetector(*hsv)
            elif a.detector == "yolo":
                detector = YoloTarget(a.yolo, a.target_class, conf=0.4)
            else:
                # 결합 모드: 신뢰도 낮은 박스도 받아서 '기억 위치 근처'일 때만 쓰도록 문턱을 낮춤
                if a.yolo.endswith(".pth"):                      # Mask R-CNN (maskrcnn_target.py)
                    from maskrcnn_target import MaskRCNNTarget
                    net = MaskRCNNTarget(a.yolo, conf=a.yolo_conf)
                else:
                    net = YoloTarget(a.yolo, a.target_class, conf=a.yolo_conf)
                detector = FusedDetector(net, ColorConeDetector(*hsv))
        if gimbal_source is None:
            from camera_jetson import LatestFrame
            gsrc = LatestFrame(a.gimbal_rtsp)          # YOLO 가 느려도 항상 최신 프레임 처리
        else:
            gsrc = gimbal_source
        # HOLD(놓쳤을 때 예측 안 함)이면 가려진 로버 위치를 라바콘–로버 거리 계산에 쓰지 않음
        rover_pred = lambda: (None if trk.kf.x is None or (trk.lost_mode == "hold" and trk.state != "TRACK")
                              else trk.kf.x[:2].copy())
        if a.rover_link:
            from rover_link import RoverLink
            link = RoverLink(a.rover_link)
            print(f"로버 통신: {a.rover_link} 로 라바콘 상대위치 전송 ({'광통신 시리얼' if link.kind == 'serial' else 'UDP'})")

        if a.down_cone_fix:
            from down_cone import DownConeFix
            from target_tracker import YoloTarget
            dfix = DownConeFix(YoloTarget(a.down_yolo, conf=a.yolo_conf), det.K, det.dist, cfg["tag_height"])
            print(f"[하방 정밀] 켜짐: 로버가 라바콘 {dfix.near_m:.0f} m 안에서 멈추면 {os.path.basename(a.down_yolo)} 로 측정")

        def on_result(res):
            if link is not None:
                link.send(res, worker.cone_world(), len(worker._mem), hist.rover_hdg_near(res["t"]))
            if on_target is not None:
                on_target(res)
        scanner = None
        if a.lidar_scan:
            import roi_scan

            def att_now():
                return px4.att if (px4 and px4.att) else (att_fn() if att_fn else (0.0, 0.0, 0.0))

            def lidar_pose(t=None):
                """roi_scan 의 pose_fn: (북, 동, −지면높이), 롤, 피치, yaw — 메인 루프 기록(History) + PX4 자세"""
                st = hist.at(t) if t is not None else None
                if st is None:
                    cur = hist.latest()
                    st = (cur[1], cur[2], cur[3]) if cur is not None else (np.zeros(2), 0.0, 0.0)
                roll, pitch, _ = att_now()
                return np.array([st[0][0], st[0][1], -float(st[2])]), roll, pitch, float(st[1])
            if lidar_gimbal is None:
                from lidar_hw import BgcLidarGimbal, TF03Serial
                lidar_gimbal, tf03 = BgcLidarGimbal(a.bgc_port, att_now), TF03Serial(a.tf03_port)
            scanner = roi_scan.RoiScanner(lidar_gimbal, tf03, lidar_pose,
                                            sweep_dps=a.lidar_sweep or None)
            print("짐벌 LiDAR ROI 스캔 켜짐")
        worker = TargetWorker(gsrc, detector, gimbal, K_gimbal, hist, rover_predict=rover_pred, rover_age=trk.rover_age,
                              rover_label=lambda: "로버오도메트리" if trk.odom_active else "로버예측",
                              latency=a.latency, on_result=on_result, auto_latency=not a.no_auto_latency, lidar=scanner)
        worker.trk.base_radius = a.cone_radius
        worker.start()
        if worker_out is not None:
            worker_out["worker"] = worker
        print("target 측정 스레드 시작")
    last_target_print = 0.0
    viz_on = a.show or a.record or viz_hook is not None
    if viz_on:
        import viz
        vmap = viz.MapView(size=540, span=40.0)
        writer = None

    period = 1.0 / cfg["rate_hz"]
    # 경과 시간은 monotonic 시계로: 벽시계(time.time)는 NTP 동기화로 앞뒤로 뛸 수 있음 → t 음수 → send_vo 에서
    # struct.error 로 프로그램이 죽음 (SITL fault_lidar 실행에서 WSL 시계 되감김으로 실제 발생, 2026-11-06)
    t0 = time.monotonic(); prev_xy = np.zeros(2); prev_t = 0.0; last_state = None; vo_vel = np.zeros(2)
    try:
        while True:
            t_loop = time.time()
            if px4:
                px4.poll()
            roll, pitch, yaw = px4.att if px4 else (att_fn() if att_fn else (0.0, 0.0, 0.0))
            ok, frame = cap.read()
            if not ok:
                if a.video:
                    break                                       # 영상 끝
                continue
            n_frame += 1
            t = n_frame / vid_fps if a.video else time.monotonic() - t0
            gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # 1) 태그 → 로버 상대위치 (기수기준 수평: 앞, 오른쪽)
            p_cam, corners = det.detect(gray)
            rel = None; tag_down = None; hdg_b = None
            R_bc = MOUNTS[cfg["down_cam_mount"]]
            R_level = make_R_wc(roll, pitch, 0.0, R_bc)        # yaw=0 → '기수 방향 기준 수평 좌표'
            if p_cam is not None:
                v = R_level @ p_cam
                rel = (float(v[0]), float(v[1]))
                tag_down = float(v[2])                         # 태그까지 수직거리 (고도 대체값으로 사용)
                if det.tag_R is not None:
                    # 로버 기수를 드론 기수 기준으로 (시계 방향 +): 태그 x축을 수평면에 투영한 방향 + 붙인 방향 보정
                    ax = R_level @ det.tag_R[:, 0]
                    if math.hypot(ax[0], ax[1]) > 0.5:
                        hdg_b = (math.atan2(ax[1], ax[0]) + cfg["tag_yaw_offset"] + math.pi) % (2 * math.pi) - math.pi
            pad_rel = pad_h = None                             # 착륙 마커 (바닥) 상대위치·수직거리
            if det.pad is not None:
                v = R_level @ det.pad
                pad_rel, pad_h = (float(v[0]), float(v[1])), float(v[2])

            # 2) VO → 드론 위치. 로버(태그 중심에서 vo_exclude_m 안쪽)는 특징점에서 제외
            #    원래는 '태그 크기의 3배' (0.30 m 태그 → 0.9 m). 태그를 0.56 m 로 키우면 1.7 m 가 되어 VO 화면 대부분이 빠지고
            #    VO 오차가 커짐 (Gazebo 반복 시험 7~9%) → 태그 크기와 상관없이 0.9 m 로
            small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            box = None
            if corners is not None:
                c = corners * scale; cx, cy = c.mean(0)
                r = np.ptp(c, axis=0).max() * cfg["vo_exclude_m"] / cfg["tag_size"]
                box = (cx - r, cy - r, cx + r, cy + r)
            R_wc = make_R_wc(roll, pitch, yaw, R_bc)
            lidar_rng = lidar.get(cfg["lidar_max_age"]) if lidar else None
            # 로버 바로 위 정지 추종: 태그가 LiDAR 발자국(TF02 3° → 고도의 약 3%) + 판 크기 안이면 LiDAR 가 로버 윗면을 잼
            rover_under = (rel is not None and tag_down is not None
                           and math.hypot(*rel) < cfg["rover_under_r"] + 0.03 * tag_down)
            if px4 and lidar_rng is not None and not rover_under:
                px4.send_distance(lidar_rng)        # 로버 윗면 값은 PX4 지형 추정에 안 보냄 (0.3 m 계단)
            baro = px4.alt if px4 else None
            rng_down, h_src = pick_height(lidar_rng, tag_down, baro, R_wc, cfg, rng_down, height_state, rover_under)
            _, xy = vo.update(small, R_wc, rng_down, exclude_box=box)
            if lowalt is not None and rng_down * R_wc[2, 2] < 2.5 and len(lowalt[0]) < 600:
                lowalt[0].append(small.copy())
                lowalt[1].append([t, *vo.pos, rng_down * R_wc[2, 2], roll, pitch, yaw, vo.last_quality,
                                  -1.0 if lidar_rng is None else lidar_rng])
            pos_src = "vo"
            if a.pos_from_rover and rel is not None and trk.odom is not None and trk.odom.fresh():
                # 로버가 보이면 드론 위치 = 로버 오도메트리 + 좌표 차이 − 태그로 잰 로버 상대위치 (VO 대신).
                # 좌표 차이(드론 VO 좌표 ↔ 로버 오도메트리 좌표)는 처음 같이 보였을 때(VO 오차 ≈ 0) 한 번 정함.
                # 구조물 근처에서 VO 가 틀어져도 로버가 보이는 동안은 영향 없음. 가려지면 여기서 맞춘 위치부터 VO 로 이어 감
                o = trk.odom.latest()
                rel_w = body_to_world(rel, yaw)
                if rover_anchor is None:
                    rover_anchor = xy + rel_w - o
                xy_r = o + rover_anchor - rel_w
                if np.linalg.norm(xy_r - xy) > 0.3:
                    # 가려진 동안 VO 가 쌓은 오차만큼 위치가 튐 → PX4 에 리셋으로 알리고, 속도 계산에서는 이 튐을 뺌
                    pos_reset += 1
                    prev_xy = prev_xy + (xy_r - xy)
                xy = xy_r
                vo.pos = xy.copy()
                pos_src = "rover"
            if (auto is not None and auto.pad_land and pad_rel is not None and pad_h is not None and pad_h <= 5.0
                    and auto.phase in ("RETREAT", "DESCEND")):
                # 착륙 마커가 보이면 드론 위치 = 마커 고정 위치 − 마커 상대위치 (VO 대신, 로버 태그 보정과 같은 방식).
                # VO 만 쓰면 위치가 늦게 따라와 마커 둘레를 ±0.5~1 m 흔들리고, 1.5 m 아래에서는 VO 가 1 s 에 3 m 씩 튐 (Gazebo padtest2_1)
                rel_w = body_to_world(pad_rel, yaw)
                if pad_anchor is None:
                    pad_anchor = xy + rel_w
                xy_p = pad_anchor - rel_w
                if np.linalg.norm(xy_p - xy) > 0.3:
                    pos_reset += 1
                    prev_xy = prev_xy + (xy_p - xy)
                xy = xy_p
                vo.pos = xy.copy()
                pos_src = "pad"
            # --auto: 지상·저고도(land_h 아래)에서는 VO 추적점이 모자람 (SITL 지상 0.1 m: 14점 < vo_min_points)
            #   → 이륙 전·이륙 직후·LAND 중에는 직전 위치로 고정해 PX4 에 보냄. 시동 전 기체는 안 움직이므로 OFFBOARD·시동 가능.
            #   대가: 그 높이를 지나는 1~2 s 동안 바람에 밀려도 PX4 는 정지로 믿음
            # 자동 이착륙 판단용 높이: pick_height 와 LiDAR 중 낮은 값. pick_height 는 LiDAR 가 짧으면 '장애물' 로 보고
            # 기압계 값을 쓰는데, 지면 근처에서 이게 3 m 높게 나와 LAND 를 못 하고 OFFBOARD 하강 그대로 땅에 닿음 (SITL auto6)
            h_auto = rng_down * R_wc[2, 2] if lidar_rng is None else min(rng_down, lidar_rng) * R_wc[2, 2]
            # 마커 착륙: TOUCH(마커 놓친 뒤 수직 하강)는 VO 품질과 상관없이 위치 고정 — 1 m 아래 VO 는 추적점이 있어도 1 s 에 3 m 튀어
            # PX4 가 1.4 m 옆으로 밀림 (Gazebo padtest2_1). 마커 높이 pad_slow_h 아래 DESCEND 는 VO 부족할 때 고정 (h_auto 는 기압이라 높게 나옴)
            low_hold = (auto is not None
                        and (auto.phase == "TOUCH"
                             or (vo.last_quality < cfg["vo_min_points"] and pos_src != "pad"
                                 and ((auto.phase in ("READY", "ARM", "TAKEOFF", "LANDING") and h_auto < auto.land_h)
                                      or (auto.phase == "DESCEND" and auto.pad_state == "lock" and auto.pad_h is not None
                                          and auto.pad_h <= auto.pad_slow_h)))))
            if low_hold:
                xy = prev_xy.copy()
                vo.pos = xy.copy()
                pos_src = "hold"

            # 기록 (target 스레드가 '짐벌 프레임 촬영 순간' 값을 찾아 씀)
            rover_w_meas = None if rel is None else xy + body_to_world(rel, yaw)
            pad_w = None if pad_rel is None else xy + body_to_world(pad_rel, yaw)
            rover_hdg_w = None if hdg_b is None else yaw + hdg_b   # 로버 기수 (드론 world, 북에서 동쪽으로)
            hist.add(time.time(), xy, yaw, rng_down * R_wc[2, 2], rover_w_meas, rover_hdg_w)
            if dfix is not None and worker is not None:
                fx = dfix.update(time.time(), frame, rover_w_meas, rel, tag_down, R_level, yaw, worker.cone_world(), hdg_b)
                if dfix.active and link is not None:
                    link.hold_normal(1.0)                      # 로버가 라바콘 5 m 안이면 일반 값(A8) 안 보냄 (하방 정밀 값만)
                if fx is not None and link is not None and link.send_precise(fx["target_fl"]):
                    if link.n_precise % 5 == 1:
                        print(f"[하방 정밀] 전송 {link.n_precise}: 로버 기준 라바콘 앞 {fx['target_fl'][0]:+.2f} 왼쪽 {fx['target_fl'][1]:+.2f} m "
                              f"(측정 {fx['n']}, 검출 {dfix.n_det} 놓침 {dfix.n_miss} 버림 {dfix.n_gate})", flush=True)

            # 3) 상태 머신 → 명령 (VO 속도는 짧은 저역통과)
            dt = max(1e-3, t - prev_t)
            vo_vel = 0.7 * vo_vel + 0.3 * (xy - prev_xy) / dt
            alt = px4.alt if (px4 and px4.alt is not None) else None
            cone_w = worker.cone_world() if worker is not None else None
            # 로버 도착: odom = 로버가 보낸 arrived, camera = 하방 카메라로 판단 (광통신 단방향)
            rover_arrived = (cam_arrival.update(t, rover_w_meas, cone_w) if cam_arrival is not None
                             else trk.odom is not None and trk.odom.arrived())
            yaw_goal = worker.search_yaw() if worker is not None else None    # 라바콘 못 찾았으면 기수 돌려 탐색
            vx, vy, yr, vz, state = trk.update(t, xy, yaw, rel, alt=alt, drone_vel_world=vo_vel,
                                               keep_in_view=cone_w, yaw_goal=yaw_goal,
                                               yaw_force=worker.scan_yaw() if worker is not None else None)
            trk_vx, trk_vy, auto_cmd = vx, vy, 0
            if link is not None:
                link.enabled = (px4 is None) or px4.mode == "OFFBOARD"     # 드론이 로버를 따라가는 중일 때만 전송
            if state != last_state:
                print(f"[{t:6.1f}s] 상태 → {state}")
                last_state = state

            # 4) 전송
            act, vo_ok, done = None, None, False
            if px4:
                # VO 추적이 실패한 프레임(특징점 부족)은 보내지 않음. 같은 위치를 계속 보내면 PX4 가
                # '정지 중'으로 믿고 실제로는 바람에 밀려감. 안 보내면 PX4 가 약 5초 뒤 스스로 failsafe(ALTCTL 등)로 전환 (SITL 확인)
                vo_ok = vo.last_quality >= cfg["vo_min_points"] or low_hold or pos_src == "pad"
                if vo_ok:
                    px4.send_vo(int(t * 1e6), xy, vo_vel, pos_reset % 256, z=-(alt or 0.0))   # z: 기압고도(NED 라 음수)
                if auto is not None:
                    before = auto.phase
                    act, cmd = auto.step(t, px4.mode, px4.armed, h_auto,
                                         rover_arrived, vo_ok, drone_xy=xy, yaw=yaw,
                                         rover_xy=None if trk.kf.x is None else trk.kf.x[:2], cone_xy=cone_w, baro=px4.alt,
                                         failsafe=px4.failsafe, battery=px4.battery,
                                         pad_xy=pad_w, pad_h=pad_h, baro_raw=px4.baro_raw)
                    if act:
                        px4.command(act)
                        if act == "disarm" and auto.phase == "TOUCH":
                            print(f"[{t:6.1f}s] 자동 착지 확인(마커) → 강제 시동 끄기 (마커 놓친 높이 {auto.h_touch0:.2f} m, "
                                  f"{t - auto.t_touch0:.1f} s 전, 기압 원시 {px4.baro_raw})")
                        elif act == "disarm":
                            print(f"[{t:6.1f}s] 자동 착지 확인 → 강제 시동 끄기 (높이 {h_auto:.2f} m, 기압 {auto.baro0:.2f} → {px4.alt:.2f} m)")
                    if cmd is not None:
                        vx, vy, vz, yr = cmd
                        auto_cmd = 1
                    if auto.phase != before:
                        why = (" — 배터리 부족" if auto.phase == "RETREAT" and auto.bat_low else
                               " — 임무 시간 초과" if auto.phase == "RETREAT" and auto.timed_out else
                               " — VO 끊김" if auto.phase == "LANDING" and auto.vo_landed and before != "PAUSED" else "")
                        print(f"[{t:6.1f}s] 자동 {before} → {auto.phase} (모드 {px4.mode}, 높이 {h_auto:.1f} m){why}")
                    if auto.phase == "PAUSED" and act:
                        print(f"[{t:6.1f}s] 자동 PAUSED: {act} 요청 (모드 {px4.mode}, VO {'정상' if vo_ok else '없음'}, failsafe {px4.failsafe})")
                    done = auto.phase == "DONE"
                if px4.mode == "OFFBOARD":
                    px4.send_velocity_body(vx, vy, vz, yr)
                else:
                    px4.send_velocity_body(0, 0, 0, 0)          # OFFBOARD 진입 조건(setpoint 스트림) 유지용
            elif int(t * 2) != int((t - period) * 2):
                print(f"[{t:6.1f}s] {state:7s} rel={rel} VO=({xy[0]:.2f},{xy[1]:.2f}) "
                      f"cmd vx {vx:+.2f} vy {vy:+.2f} vz {vz:+.2f} yaw {math.degrees(yr):+.0f}°/s "
                      f"VO점 {vo.last_quality} 높이 {rng_down:.2f}m({h_src})")
            if flog is not None:
                od = trk.odom
                le = None if worker is None else worker.lat_est
                flog.row(t=float(t), wall=f"{time.time():.3f}", px4_boot_ms=px4.boot_ms if px4 else None,
                         rover_ts=od.rover_ts if od is not None else None,
                         mode=px4.mode if px4 else None, armed=int(px4.armed) if px4 else None,
                         auto_phase=auto.phase if auto else None, auto_act=act, state=state, pos_src=pos_src,
                         x_n=float(xy[0]), x_e=float(xy[1]), vo_q=vo.last_quality,
                         vo_sent=None if vo_ok is None else int(vo_ok), pos_reset=pos_reset,
                         h_auto=float(h_auto), rng_down=float(rng_down * R_wc[2, 2]), h_src=h_src, lidar=None if lidar_rng is None else float(lidar_rng),
                         baro=None if baro is None else float(baro), roll=float(roll), pitch=float(pitch), yaw=float(yaw),
                         tag_f=None if rel is None else rel[0], tag_r=None if rel is None else rel[1],
                         rover_hdg_b=hdg_b, rover_hdg_w=rover_hdg_w,
                         tx_x=None if (link is None or link.last is None) else float(link.last[0]),
                         tx_y=None if (link is None or link.last is None) else float(link.last[1]),
                         rover_n=None if trk.kf.x is None else float(trk.kf.x[0]),
                         rover_e=None if trk.kf.x is None else float(trk.kf.x[1]),
                         odom_fresh=None if od is None else int(od.fresh()), rover_arrived=int(rover_arrived),
                         cone_n=None if cone_w is None else float(cone_w[0]), cone_e=None if cone_w is None else float(cone_w[1]),
                         cmd_vx=float(vx), cmd_vy=float(vy), cmd_vz=float(vz), cmd_yr=float(yr),
                         loop_ms=round((time.time() - t_loop) * 1000, 1),
                         lat_used=None if worker is None else float(worker.trk.latency),
                         lat_est=None if (le is None or le.est is None) else float(le.est),
                         lat_q=None if (le is None or le.quality is None) else float(le.quality),
                         lat_st=None if le is None else le.status,
                         trk_vx=float(trk_vx), trk_vy=float(trk_vy), auto_cmd=auto_cmd,
                         vo_vn=float(vo_vel[0]), vo_ve=float(vo_vel[1]),
                         ff_vx=float(trk.follow.rover_vel[0]), ff_vy=float(trk.follow.rover_vel[1]),
                         kf_vn=None if trk.kf.x is None else float(trk.kf.x[2]),
                         kf_ve=None if trk.kf.x is None else float(trk.kf.x[3]),
                         vo_why=vo.last_reason, vo_ntrk=vo.last_n_track, vo_step=vo.last_step,
                         pad_n=None if pad_w is None else float(pad_w[0]), pad_e=None if pad_w is None else float(pad_w[1]),
                         pad_h=pad_h, pad_st=auto.pad_state if auto else None,
                         braw=px4.baro_raw if px4 else None)
            if gcs is not None:                                   # 지상국으로 최신 상태 넘김 (참조만, 기다리지 않음)
                try:
                    gcs.push(gray, p_cam, corners, det.tag_R, dict(
                        rel=rel, tag_down=tag_down, hdg_b=hdg_b, state=state, dry_run=px4 is None,
                        mode=px4.mode if px4 else None, armed=bool(px4.armed) if px4 else None,
                        battery=px4.battery if px4 else None, auto_phase=auto.phase if auto else None,
                        track_alt=float(trk.track_alt),
                        height=float(rng_down * R_wc[2, 2]), h_src=h_src, vx=float(vx), vy=float(vy), vz=float(vz),
                        x_n=float(xy[0]), x_e=float(xy[1]), vo_q=int(vo.last_quality),
                        loop_ms=(time.time() - t_loop) * 1000))
                except Exception as e:
                    print(f"[지상국 오류 — 비행 계속] {e}")
            if done:
                break
            if worker is not None and time.time() - last_target_print > 1.0:
                r = worker.latest()
                last_target_print = time.time()
                if r is not None and r["dist"] is not None:
                    print(f"[{t:6.1f}s] TARGET 위치 ({r['target_w'][0]:.1f}, {r['target_w'][1]:.1f}) m | "
                          f"target–로버 거리 {r['dist']:.2f} m ({r['rover_src']}) | 짐벌 중앙오차 {r['gimbal_err_deg']:.1f}°")
                elif r is None:
                    print(f"[{t:6.1f}s] TARGET 탐색 중")
            # ---- 화면 표시 / 녹화 ----
            if viz_on:
                tres = worker.latest() if worker is not None else None
                d_img = viz.draw_down(gray, corners, (vo.prev_pts, small.shape[1]) if vo.prev_pts is not None else None,
                                      state, [f"height {rng_down * R_wc[2, 2]:.1f} m ({h_src})", f"VO points {vo.last_quality}"])
                g_img = None
                if worker is not None and worker.last_view is not None:
                    gf, gdet, gst = worker.last_view
                    gl = [f"target: {gst}"]
                    if tres is not None and tres["dist"] is not None:
                        lab = {"동시관측": "same instant", "로버오도메트리": "rover hidden: rover odometry"}.get(tres["rover_src"], "rover predicted")
                        gl.append(f"target-rover {tres['dist']:.2f} m ({lab})")
                    g_img = viz.draw_gimbal(gf, gdet, gl)
                elif worker is not None:                       # 첫 짐벌 프레임 전: 같은 크기 빈 화면 (녹화 크기 고정)
                    g_img = viz.draw_gimbal(np.zeros_like(d_img), None, ["waiting for gimbal video"])
                rover_est = None if trk.kf.x is None else trk.kf.x[:2].copy()
                if viz_hook is not None:
                    viz_hook(dict(t=time.time(), down=d_img, gimbal=g_img, state=state, xy=xy.copy(), yaw=yaw,
                                  rover_est=rover_est, target=tres, height=rng_down * R_wc[2, 2], vo_q=vo.last_quality, pos_src=pos_src))
                else:
                    vmap.add("drone (VO)", xy); vmap.add("rover (est)", rover_est)
                    cur = {"drone (VO)": (xy, yaw), "rover (est)": (rover_est, None)}
                    if tres is not None:
                        cur["target"] = (tres["target_w"], None)
                    m_img = vmap.draw(cur, styles={"drone (VO)": ((200, 120, 0), 2), "rover (est)": ((0, 160, 0), 2),
                                                   "target": ((0, 120, 255), 1)})
                    comp = viz.compose([d_img, g_img, m_img])
                    if a.record:
                        if writer is None:
                            writer = cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*"mp4v"), cfg["rate_hz"],
                                                     (comp.shape[1], comp.shape[0]))
                        writer.write(comp)
                    if a.show:
                        cv2.imshow("rover follow", comp)
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            break
            if stop_after is not None and time.monotonic() - t0 > stop_after:
                break
            prev_xy, prev_t = xy, t
            if not a.video:
                time.sleep(max(0.0, period - (time.time() - t_loop)))
    except KeyboardInterrupt:
        pass
    finally:
        if px4:
            for _ in range(10):
                px4.send_velocity_body(0, 0, 0, 0); time.sleep(0.05)
        if worker is not None:
            worker.stop()
        if viz_on and viz_hook is None and writer is not None:
            writer.release()
        if hasattr(cap, "release"):
            cap.release()
        if lidar:
            lidar.stop()
        if lowalt is not None and lowalt[0]:
            # meta 열: t, VO 북, VO 동, 높이, roll, pitch, yaw, VO 추적점 수, LiDAR 거리(-1 = 없음)
            np.savez_compressed(a.record_lowalt, frames=np.array(lowalt[0]), meta=np.array(lowalt[1]), K=K_vo,
                                mount=cfg["down_cam_mount"])
            print(f"저고도 VO 기록 {len(lowalt[0])}장 → {a.record_lowalt}")
        if flog is not None:
            flog.close()
            print(f"비행 기록 저장: {a.log_dir}")


if __name__ == "__main__":
    main()
