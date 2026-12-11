"""
카메라(A8)–라이다(BGC 짐벌 + TF03) 조준 지상 시험 — 2026-12-06
드론을 띄우지 않는다 (PX4 없어도 됨, 프로펠러 빼기). 기체를 평평한 곳(책상 위 권장)에 두고 시험한다.
비행 코드와 같은 계산(roi_scan.pixel_ray_world / aim_command / beam_point / run_roi_scan)을 그대로 쓴다.

~/rover_tracking 에서 실행 (roi_scan.py, lidar_hw.py, siyi_gimbal.py, camera_jetson.py, gimbal_calib.yaml, lidar_ports.conf)

  python3 aim_check.py snap                                   # A8 한 장 저장 (중앙 십자 + 1° 눈금), 해상도·K 확인 (모터 안 움직임)
  python3 aim_check.py signs --move --step-wait               # ★ BGC 롤·피치 부호 (레이저 점이 가는 방향을 눈으로)
  python3 aim_check.py laser --cam-h 1.10 --move              # ★ 레이저 포인터로 조준 오차 [deg] (라이다 없이, 바닥에 점)
  python3 aim_check.py laser --cam-h 1.10 --points 9 --move   #   3×3 점 → 부호·캘리브레이션·고정 오차 판정
  python3 aim_check.py aim  --cam-h 1.10 --dist 3.0 --move [--grid 7]            # TF03 거리로 조준 확인
  python3 aim_check.py aim  --cam-h 1.10 --dist 3.0 --move --virtual-tf03        # 라이다 없이 (가상 TF03)
  python3 aim_check.py scan --cam-h 1.10 --box 900 480 1020 640 --cone-dist 3.0 --move                # 실제 ROI 스캔
  python3 aim_check.py scan --cam-h 1.10 --virtual-tf03 --cone 3.0 0.2 --move    # 가상 라바콘 (상자는 자동으로 계산)

  --cam-h   A8 렌즈 중심의 바닥 높이 [m] (줄자)
  --dist    aim: A8 렌즈 → 목표 거리 [m]. 없으면 그 픽셀 광선이 바닥과 만나는 곳
  --cone N E  가상 라바콘 위치 [m] (기체 중심 기준 앞 N, 오른쪽 E. 여러 개 가능)
  --a8 PAN TILT  A8 을 먼저 이 각도로 돌림 (pan 오른쪽 +, tilt 아래 +). --move 필요
  --virtual-tf03  TF03 대신 twin_tf03.VirtualTF03 (실물 짐벌 되읽기로 가상 장면 거리)

laser 준비: 레이저 포인터를 TF03 자리에 빔과 평행하게 고정 (+ 약 80 g 추로 TF03 무게 맞춤).
  기체를 책상 위에 두고 A8 을 25~35° 아래로 (--a8 0 30) → 바닥 2~4 m 에 점이 생김. 실내, 반짝이지 않는 바닥.
  시작할 때 레이저를 바로 아래(수평기준 피치 90°)로 숙여 '점 없는' 기준 사진을 찍고, 점마다 그 사진과의 차이로 빨간 점을 찾는다.
  주의: 수평 앞(피치 0° 근처)으로는 옆으로 못 겨눔 (yaw 축 없음, 롤은 빔 축을 돌릴 뿐) → 벽보다 바닥이 맞다.

★ 가상 TF03 은 부호·장착·캘리브레이션 오차를 못 잡는다 (코드가 믿는 빔 방향으로 거리를 만들기 때문). 그건 laser 로.
모터 안전: signs·laser·aim --move·scan --move·--a8 는 짐벌을 움직인다. 손·케이블 치우고 실행.
BGC 는 DTR/RTS 를 내린 채 연다 (bgc_gimbal_test.py 와 같음). 끝나면 제어권을 돌려주고(모드 0) 포트를 닫는다.
"""
import argparse
import math
import os
import struct
import sys
import threading
import time

import numpy as np

import roi_scan as rs

CMD_CONTROL, CMD_MOTORS_ON = 67, 77
HERE = os.path.dirname(os.path.abspath(__file__))
PARK = (0.0, 90.0)                      # 수평 기준 (롤, 피치): 바로 아래 — laser 기준 사진, 끝낼 때 자세


# ================= 장치 열기 (PC 모의 시험은 이 함수들을 가짜로 바꿔 끼움) =================
def conf(key):
    p = os.path.join(HERE, "lidar_ports.conf")
    if os.path.exists(p):
        for line in open(p):
            if line.startswith(key + "="):
                return line.strip().split("=", 1)[1] or None
    return None


def load_calib(path):
    import cv2
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        sys.exit(f"캘리브레이션 파일 없음: {path}")
    K = fs.getNode("camera_matrix").mat()
    D = fs.getNode("dist_coeffs").mat()
    wh = (int(fs.getNode("image_width").real() or 0), int(fs.getNode("image_height").real() or 0))
    m = fs.getNode("measured")
    measured = None if m.empty() else int(m.real())
    fs.release()
    if measured == 0:
        print("[주의] gimbal_calib.yaml 은 실측값이 아님 (measured: 0). 화면 가장자리 결과는 믿기 어려움")
    return K, D, wh


def open_a8(a):
    from siyi_gimbal import SiyiGimbal
    g = SiyiGimbal(a.a8_ip)
    g.set_mode("lock")
    g.start_attitude_stream(50)
    if a.a8:
        if not a.move:
            sys.exit("--a8 는 A8 을 움직입니다. --move 를 붙여 다시 실행")
        g.set_angles(*a.a8)
        time.sleep(2.5)
    return g


def open_bgc(port, att_fn, speed_dps=60.0):
    """lidar_hw.BgcLidarGimbal 과 같은 객체를 DTR/RTS 를 내린 채로 연다 (lidar_hw 원본은 그대로)"""
    import serial
    import lidar_hw as lh
    g = lh.BgcLidarGimbal.__new__(lh.BgcLidarGimbal)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.02
    s.dtr = False
    s.rts = False
    s.open()
    time.sleep(0.3)
    s.reset_input_buffer()
    g.ser, g.att_fn, g.speed = s, att_fn, speed_dps
    g.lock = threading.Lock()
    g.h = None
    g._guess = (0.0, 45.0)
    g.stop = False
    threading.Thread(target=g._poll, args=(50,), daemon=True).start()
    with g.lock:
        s.write(lh.bgc_frame(CMD_MOTORS_ON))
    return g


def close_bgc(g):
    if not hasattr(g, "ser"):                      # 가짜 짐벌 (PC 모의 시험)
        g.close()
        return
    import lidar_hw as lh
    try:
        with g.lock:
            g.ser.write(lh.bgc_frame(CMD_CONTROL, struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0)))   # 모드 0: 제어권 반납
        time.sleep(0.1)
    finally:
        g.stop = True
        time.sleep(0.05)
        g.ser.close()


def open_tf03(a, g, pose, scene):
    if a.virtual_tf03:
        import twin_tf03
        print("TF03: 가상 (twin_tf03, 실물 짐벌 되읽기 기준) — 부호·장착 오차는 못 잡음")
        return twin_tf03.VirtualTF03(scene, lambda t=None: pose, gimbal=g)
    import lidar_hw as lh
    p = a.tf03_port or conf("TF03")
    if not p:
        sys.exit("TF03 포트 모름 → python3 lidar_find_ports.py 먼저, 또는 --tf03-port (라이다 없으면 --virtual-tf03)")
    return lh.TF03Serial(p)


def open_frames(a):
    """최신 프레임 소스: .read(timeout) → (ok, frame BGR), .release()"""
    from camera_jetson import LatestFrame
    return LatestFrame(a.rtsp)


# ================= 공통 =================
def undistort_px(u, v, K, D):
    """원본 픽셀 → 왜곡 없앤 픽셀 (roi_scan.pixel_ray_world 는 왜곡을 모름)"""
    if D is None or not np.any(D):
        return float(u), float(v)
    import cv2
    p = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, np.asarray(D, np.float64), P=K)[0, 0]
    return float(p[0]), float(p[1])


def ground_pose(a):
    """기체 원점 pose (roi_scan 형식). world = 기수 방향이 북(yaw 0), 바닥 z = 0"""
    h_origin = a.cam_h + rs.CAM_OFS_B[2]                 # 카메라가 원점보다 CAM_OFS_B[2] 아래 (FRD)
    return np.array([0.0, 0.0, -h_origin]), math.radians(a.roll), math.radians(a.pitch), 0.0


def cam_pos(pose):
    return np.asarray(pose[0]) + rs.R_wb(*pose[1:]) @ rs.CAM_OFS_B


def lidar_pos(pose):
    return np.asarray(pose[0]) + rs.R_wb(*pose[1:]) @ rs.LIDAR_OFS_B


def project_px(p_w, K, pan, tilt, yaw, cam):
    """world 점 → A8 픽셀 (왜곡 없는 모델, roi_scan.pixel_ray_world 의 역). 카메라 뒤면 None"""
    R_L = rs.rz(math.radians(pan)) @ rs.ry(-math.radians(tilt))
    f, r, d = R_L.T @ rs.rz(yaw).T @ (np.asarray(p_w, float) - cam)
    if f <= 1e-6:
        return None
    return float(K[0, 0] * r / f + K[0, 2]), float(K[1, 1] * d / f + K[1, 2])


def wait_a8(g, timeout=3.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        ang = g.angles()
        if ang is not None:
            time.sleep(0.3)                              # 멈춘 값인지 확인
            ang2 = g.angles()
            if ang2 is not None and math.hypot(ang2[0] - ang[0], ang2[1] - ang[1]) < 0.3:
                return ang2
        g.request_attitude()
        time.sleep(0.1)
    sys.exit("A8 자세 응답 없음 (이더넷·IP 192.168.144.x 확인)")


def start_bgc(a, att):
    p = a.bgc_port or conf("BGC")
    if not p:
        sys.exit("BGC 포트 모름 → python3 lidar_find_ports.py 먼저, 또는 --bgc-port")
    g = open_bgc(p, lambda: att)
    t_end = time.time() + 3.0
    while g.horizon() is None:
        if time.time() > t_end:
            close_bgc(g)
            sys.exit(f"BGC 되읽기 없음 ({p}). 짐벌 배터리 전원·포트 확인 (python3 bgc_gimbal_test.py {p} info)")
        time.sleep(0.05)
    return g


def need_move(a, what="라이다 짐벌"):
    if not a.move:
        sys.exit(f"{what}이 움직입니다. 손·케이블을 치우고 --move 를 붙여 다시 실행")


def settle(g, jt, tol=0.5, timeout=3.0):
    """관절각이 목표 jt 의 tol 안에 0.2 s 머물 때까지 → (관절각, 걸린 시간 또는 None)"""
    t0 = time.time()
    t_in = None
    j = None
    while time.time() - t0 < timeout:
        time.sleep(0.01)
        j = g.joints()
        if j is None:
            continue
        if abs(j[0] - jt[0]) < tol and abs(j[1] - jt[1]) < tol:
            t_in = t_in or time.time()
            if time.time() - t_in >= 0.2:
                return j, t_in - t0
        else:
            t_in = None
    return j, None


def park(g, att):
    jt = rs.joints_for_horizon(PARK[0], PARK[1], att[0], att[1])
    g.command(*PARK)
    return settle(g, jt, tol=1.0, timeout=4.0)


def tf03_median(tf, sec):
    t0 = time.time()
    time.sleep(sec)
    s = tf.samples_between(t0, time.time())
    good = [r for _, r, _ in s if r is not None]
    return (float(np.median(good)) if good else None), len(good), len(s)


def scene_from_args(a, discs=()):
    import twin_tf03
    return twin_tf03.Scene(cones=[tuple(c) for c in (a.cone or [])], discs=list(discs))


# ================= snap =================
def cmd_snap(a):
    import cv2
    K, D, wh = load_calib(a.calib)
    cap = cv2.VideoCapture(a.rtsp)
    frame = None
    for _ in range(30):
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        sys.exit(f"RTSP 영상 못 받음: {a.rtsp}")
    H, W = frame.shape[:2]
    print(f"영상 {W}x{H}, 캘리브레이션 {wh[0]}x{wh[1]}, 주점 ({K[0, 2]:.0f}, {K[1, 2]:.0f}), fx {K[0, 0]:.0f}")
    if wh != (0, 0) and (W, H) != wh:
        print("[실패] 영상 해상도가 캘리브레이션과 다름 → 비행 코드의 모든 각도가 틀어짐. 같은 해상도로 캘리브레이션할 것")
    cx, cy = int(round(K[0, 2])), int(round(K[1, 2]))
    for k in range(-5, 6):                               # 1° 눈금 (5° 마다 길게)
        du, dv = int(K[0, 0] * math.tan(math.radians(k))), int(K[1, 1] * math.tan(math.radians(k)))
        L = 25 if k % 5 == 0 else 10
        cv2.line(frame, (cx + du, cy - L), (cx + du, cy + L), (0, 255, 0), 2)
        cv2.line(frame, (cx - L, cy + dv), (cx + L, cy + dv), (0, 255, 0), 2)
    cv2.line(frame, (cx - 60, cy), (cx + 60, cy), (0, 0, 255), 1)
    cv2.line(frame, (cx, cy - 60), (cx, cy + 60), (0, 0, 255), 1)
    out = os.path.join(HERE, "aim_snap.jpg")
    cv2.imwrite(out, frame)
    print("저장:", out, "(빨간 십자 = 화면 중앙, 초록 눈금 = 1°)")


# ================= signs =================
def cmd_signs(a):
    need_move(a)
    import lidar_hw as lh
    print(f"lidar_hw: ROLL_SIGN = {lh.ROLL_SIGN:+.0f}, PITCH_SIGN = {lh.PITCH_SIGN:+.0f}")
    g = start_bgc(a, (0.0, 0.0, 0.0))
    steps = [((0.0, 30.0), "빔(레이저)이 앞쪽, 수평에서 30° 아래"),
             ((0.0, 60.0), "빔이 더 아래로 (60°)  → 반대로 위로 가면 PITCH_SIGN 뒤집기"),
             ((15.0, 45.0), "빔이 기체 오른쪽으로  → 왼쪽이면 ROLL_SIGN 뒤집기"),
             ((-15.0, 45.0), "빔이 기체 왼쪽으로"),
             ((0.0, 45.0), "가운데 (45° 아래)")]
    try:
        for (ph, th), desc in steps:
            g.command(ph, th)
            time.sleep(2.0)
            h = g.horizon()
            print(f"명령 롤 {ph:+5.1f}° 피치 {th:5.1f}° | 되읽기 롤 {h[0]:+6.2f}° 피치 {h[1]:6.2f}° | 기대: {desc}")
            if a.step_wait:
                input("  눈으로 확인 후 Enter")
    finally:
        close_bgc(g)
    print("되읽기 값은 명령과 같은 부호로 나오는 게 정상 (명령·되읽기 부호를 같이 바꾸므로 숫자로는 못 잡음).")
    print("판정은 실제 빔(레이저 점) 방향을 눈으로 본 것으로만. 틀린 축은 lidar_hw.py 의 SIGN 을 바꾼 뒤 다시 실행.")


# ================= laser =================
def _redness(f):
    f = f.astype(np.float32)
    if f.ndim == 2:
        return np.zeros_like(f), f
    return f[..., 2] - 0.5 * (f[..., 0] + f[..., 1]), f.mean(axis=2)


def _box_blur(s, k=5):
    c = np.cumsum(np.cumsum(np.pad(s, ((k, k), (k, k)), mode="edge"), 0), 1)
    H, W = s.shape
    return (c[2 * k:2 * k + H, 2 * k:2 * k + W] - c[:H, 2 * k:2 * k + W] - c[2 * k:2 * k + H, :W] + c[:H, :W]) / (2 * k) ** 2


def grab_mean(src, n=3, timeout=2.0):
    """새 프레임 n 장의 (빨강 점수, 밝기) 평균"""
    rs_, bs = [], []
    t_end = time.time() + timeout
    while len(rs_) < n and time.time() < t_end:
        ok, f = src.read(timeout=1.0)
        if ok and f is not None:
            r, b = _redness(f)
            rs_.append(r)
            bs.append(b)
    if not rs_:
        return None
    return np.mean(rs_, 0), np.mean(bs, 0)


def find_dot(cur, ref, min_peak=25.0):
    """기준(레이저 아래로 숙인 상태)과의 차이에서 빨간 점 → (u, v, 세기) 또는 None. 가운데가 하얗게 포화돼도 빨간 테두리로 찾음"""
    s = np.maximum(cur[0] - ref[0], 0) + 0.3 * np.maximum(cur[1] - ref[1], 0)
    s = _box_blur(s, 3)
    iy, ix = np.unravel_index(int(np.argmax(s)), s.shape)
    peak = float(s[iy, ix])
    if peak < min_peak:
        return None
    y0, y1, x0, x1 = max(0, iy - 25), iy + 26, max(0, ix - 25), ix + 26
    w = s[y0:y1, x0:x1]
    w = np.where(w > 0.5 * peak, w, 0.0)
    yy, xx = np.mgrid[y0:y0 + w.shape[0], x0:x0 + w.shape[1]]
    return float((xx * w).sum() / w.sum()), float((yy * w).sum() / w.sum()), peak


def laser_points(K, wh, n, frac):
    W, H = wh if wh != (0, 0) else (int(2 * K[0, 2] + 0.5), int(2 * K[1, 2] + 0.5))
    cx, cy = K[0, 2], K[1, 2]
    dx, dy = frac * W / 2, frac * H / 2
    if n <= 1:
        offs = [(0, 0)]
    elif n <= 5:
        offs = [(0, 0), (-1, -1), (1, -1), (1, 1), (-1, 1)]
    else:
        offs = [(i, j) for j in (-1, 0, 1) for i in ((-1, 0, 1) if j != 0 else (1, 0, -1))]
    return [(cx + i * dx, cy + j * dy) for i, j in offs]


def _fit(ang, err):
    ang, err = np.asarray(ang), np.asarray(err)
    if len(ang) >= 3 and np.ptp(ang) > 2.0:
        b, a0 = np.polyfit(ang, err, 1)
        return float(a0), float(b)
    return float(err.mean()), 0.0


def judge_laser(rows):
    """점별 오차 → 판정 문장들. rows: dict(ah, av, eh, ev) [deg] (각 = 화면 중심 기준, 오른쪽·아래 +)"""
    msgs = []
    eh = [r["eh"] for r in rows]
    ev = [r["ev"] for r in rows]
    worst = max(math.hypot(x, y) for x, y in zip(eh, ev))
    ah0, bh = _fit([r["ah"] for r in rows], eh)
    av0, bv = _fit([r["av"] for r in rows], ev)
    msgs.append(f"좌우 오차 = {ah0:+.2f}° + {bh:+.2f} × (좌우 각), 상하 오차 = {av0:+.2f}° + {bv:+.2f} × (상하 각), 최대 {worst:.2f}°")
    ok = worst <= 1.0
    if -2.6 <= bh <= -1.4:
        msgs.append("좌우가 거울처럼 뒤집힘 → ROLL_SIGN (또는 A8 pan 부호) 의심. signs 로 레이저가 오른쪽으로 가는지 확인")
        ok = False
    if -2.6 <= bv <= -1.4:
        msgs.append("상하가 뒤집힘 → PITCH_SIGN (또는 A8 tilt 부호) 의심")
        ok = False
    for name, b in (("좌우", bh), ("상하", bv)):
        if 0.05 <= abs(b) < 1.4:
            msgs.append(f"{name} 오차가 각도에 비례 ({b:+.2f}) → K(fx·fy) 또는 왜곡, 장착 위치/높이 의심 → 캘리브레이션 다시")
            ok = False
    for name, a0 in (("좌우", ah0), ("상하", av0)):
        if abs(a0) > 0.7:
            msgs.append(f"{name} 고정 오차 {a0:+.2f}° → 레이저가 짐벌 빔 축과 평행하지 않음, 장착 위치(LIDAR/CAM_OFS_B), A8 영점 의심")
            ok = False
    msgs.append("PASS: 레이저 점이 카메라가 겨눈 픽셀에 맞음 (모든 점 1° 안)" if ok else "FAIL: 위 항목부터 확인")
    return ok, msgs


def cmd_laser(a):
    need_move(a)
    K, D, wh = load_calib(a.calib)
    a8 = open_a8(a)
    pan, tilt = wait_a8(a8)
    pose = ground_pose(a)
    cam = cam_pos(pose)
    att = (pose[1], pose[2], 0.0)
    print(f"A8 pan {pan:+.1f}° tilt {tilt:.1f}° | 카메라 바닥 높이 {-cam[2]:.2f} m")
    src = open_frames(a)
    g = start_bgc(a, att)
    rows = []
    try:
        park(g, att)
        time.sleep(a.frame_wait)
        ref = grab_mean(src, 4)
        if ref is None:
            sys.exit("영상 프레임 없음 (RTSP 확인)")
        pts = [tuple(p) for p in a.uv] if a.uv else laser_points(K, wh, a.points, a.frac)
        print(f"\n{'목표 픽셀':>14} | {'레이저 점':>14} | 좌우 오차  상하 오차 [deg] | 관절 롤·피치")
        for u, v in pts:
            uu, vv = undistort_px(u, v, K, D)
            d = rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3])
            if a.wall_dist:
                t = a.wall_dist / d[0] if d[0] > 0.05 else None
            else:
                t = -cam[2] / d[2] if d[2] > 0.02 else None
            if t is None:
                print(f"({u:6.0f},{v:5.0f}) | 이 픽셀 광선은 바닥/벽을 안 만남 → 건너뜀")
                continue
            tgt = cam + d * t
            (ph, th), jt, clipped = rs.aim_command(tgt, pose)
            g.command(ph, th)
            j, ts = settle(g, jt)
            time.sleep(a.frame_wait)                     # RTSP 지연 (영상이 짐벌보다 늦게 옴)
            cur = grab_mean(src, 3)
            dot = None if cur is None else find_dot(cur, ref)
            tag = " ★한계" if clipped else ("" if ts is not None else " ★도달못함")
            if dot is None:
                print(f"({u:6.0f},{v:5.0f}) | {'점 못 찾음':>14} |                          | {jt[0]:+6.1f} {jt[1]:5.1f}{tag}")
                rows.append(dict(u=u, v=v, dot=None))
                continue
            du, dv = undistort_px(dot[0], dot[1], K, D)
            ah = math.degrees(math.atan((uu - K[0, 2]) / K[0, 0]))
            av = math.degrees(math.atan((vv - K[1, 2]) / K[1, 1]))
            eh = math.degrees(math.atan((du - K[0, 2]) / K[0, 0])) - ah
            ev = math.degrees(math.atan((dv - K[1, 2]) / K[1, 1])) - av
            rows.append(dict(u=u, v=v, dot=dot, ah=ah, av=av, eh=eh, ev=ev, jt=jt, clipped=clipped))
            print(f"({u:6.0f},{v:5.0f}) | ({dot[0]:6.0f},{dot[1]:5.0f}) | {eh:+8.2f}  {ev:+8.2f}        | {jt[0]:+6.1f} {jt[1]:5.1f}{tag}")
    finally:
        try:
            park(g, att)
        finally:
            close_bgc(g)
            src.release()
            a8.close()
    found = [r for r in rows if r.get("dot") is not None]
    good = [r for r in found if not r.get("clipped")]
    print()
    if len(good) < len(found):
        print(f"[주의] 관절 한계에 걸린 {len(found) - len(good)}개 점은 판정에서 뺌 (--frac 를 줄이거나 A8 을 더 아래로)")
    if not good:
        print("FAIL: 레이저 점을 하나도 못 찾음 → 레이저 켜짐·바닥이 화면 안·부호(signs) 확인. 밝은 곳이면 불을 줄이기")
        return dict(ok=False, rows=rows, msgs=["점 없음"])
    if len(good) < len(rows):
        print(f"[주의] {len(rows) - len(good)}개 점은 못 찾음 (화면 밖으로 나갔으면 부호 문제일 수 있음)")
    ok, msgs = judge_laser(good)
    for m in msgs:
        print(m)
    return dict(ok=ok, rows=rows, msgs=msgs)


# ================= aim =================
def aim_one(g, tf, tgt, pose, sec, tol=0.5):
    (ph, th), jt, clipped = rs.aim_command(tgt, pose)
    g.command(ph, th)
    j, ts = settle(g, jt, tol)
    r, n_ok, n = tf03_median(tf, sec)
    return dict(cmd=(ph, th), jt=jt, clipped=clipped, j=j, t_settle=ts, r=r, n_ok=n_ok, n=n, hz=g.horizon())


def cmd_aim(a):
    K, D, wh = load_calib(a.calib)
    a8 = open_a8(a)
    pan, tilt = wait_a8(a8)
    pose = ground_pose(a)
    cam, lid = cam_pos(pose), lidar_pos(pose)
    u, v = a.uv[0] if a.uv else (K[0, 2], K[1, 2])
    uu, vv = undistort_px(u, v, K, D)
    d = rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3])
    if a.dist:
        r_c = a.dist
    elif d[2] > 0.03:
        r_c = -cam[2] / d[2]
    else:
        sys.exit("광선이 바닥을 안 만남 (거의 수평) → --dist 로 목표 거리를 주기")
    tgt = cam + d * r_c
    (ph, th), jt, clipped = rs.aim_command(tgt, pose)
    exp = float(np.linalg.norm(tgt - lid))
    b = tgt - lid
    par = math.degrees(math.acos(max(-1.0, min(1.0, float(b @ d) / np.linalg.norm(b)))))
    print(f"A8 pan {pan:+.1f}° tilt {tilt:.1f}° | 픽셀 ({u:.0f}, {v:.0f}) → 왜곡보정 ({uu:.0f}, {vv:.0f})")
    print(f"카메라 광선 (앞·오른쪽·아래) [{d[0]:+.3f} {d[1]:+.3f} {d[2]:+.3f}], {r_c:.2f} m 앞 → ({tgt[0]:.2f}, {tgt[1]:.2f}, {tgt[2]:.2f})")
    print(f"라이다 명령: 수평기준 롤 {ph:+.2f}° 피치 {th:.2f}° (관절 롤 {jt[0]:+.2f}° 피치 {jt[1]:.2f}°){'  ★ 관절 한계에 잘림' if clipped else ''}")
    print(f"예상 TF03 거리 {exp:.3f} m | 카메라–라이다 시차 각 {par:.2f}°")
    if tgt[2] > 0.02:
        print(f"[주의] 목표점이 바닥보다 {tgt[2]:.2f} m 아래 (--dist 가 바닥까지 거리 {-cam[2] / d[2] if d[2] > 0 else float('inf'):.2f} m 보다 김)"
              " → 빔이 바닥에 먼저 닿음. --dist 를 줄이거나 빼기")
    if not a.move:
        print("(계산만. 겨누려면 --move)")
        a8.close()
        return dict(ok=None, exp=exp)
    discs = []
    if a.virtual_tf03 and not a.cone:
        discs = [(tgt, -d, a.target_r)]                  # 가상: 목표점에 카메라를 마주보는 원판 (현장의 판)
        print(f"가상 목표: 반지름 {a.target_r:.2f} m 원판 ({math.degrees(math.atan(a.target_r / r_c)):.1f}° 크기)")
    att = (pose[1], pose[2], 0.0)
    g = start_bgc(a, att)
    tf = open_tf03(a, g, pose, scene_from_args(a, discs))
    out = dict(ok=False, exp=exp)
    try:
        res = aim_one(g, tf, tgt, pose, a.sec)
        j = res["j"]
        ts = "시간초과" if res["t_settle"] is None else f"{res['t_settle']:.2f} s"
        if j is None:
            print(f"\n도달: {ts}, 관절 되읽기 없음")
            return out
        print(f"\n도달: {ts}, 관절 되읽기 롤 {j[0]:+.2f}° 피치 {j[1]:.2f}° (목표와 {math.hypot(j[0] - jt[0], j[1] - jt[1]):.2f}°)")
        if res["r"] is None:
            print(f"TF03 반사 없음 ({res['n_ok']}/{res['n']}) → 목표를 못 맞혔거나 너무 멂/가까움")
        else:
            p = rs.beam_point(pose, j[0], j[1], res["r"], res["hz"])
            miss = float(np.linalg.norm(np.cross(p - cam, d)))       # 측정점 ↔ 카메라 광선 거리
            err = res["r"] - exp
            tol = 0.1 + 0.01 * exp
            out.update(r=res["r"], err=err, miss=miss, ok=abs(err) <= tol)
            print(f"TF03 {res['r']:.3f} m (유효 {res['n_ok']}/{res['n']}) | 예상과 차이 {err:+.3f} m (허용 ±{tol:.2f})")
            print(f"측정점 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) | 카메라 광선에서 {miss:.3f} m 떨어짐")
            print("PASS: 라이다가 카메라가 가리킨 곳을 맞힘" if out["ok"] else
                  "FAIL: 거리가 다름 → 옆으로 빗나갔을 수 있음. --grid 로 어긋난 방향을 보기")
        if a.grid:
            out["grid"] = grid_map(a, g, tf, K, D, u, v, pan, tilt, pose, cam, r_c)
    finally:
        try:
            park(g, att)
        finally:
            tf.close()
            close_bgc(g)
            a8.close()
    return out


def grid_map(a, g, tf, K, D, u, v, pan, tilt, pose, cam, r_c):
    """(u, v) 둘레 픽셀 격자를 하나씩 겨눠 거리 지도. 목표에 맞은 칸의 중심 = 실제 조준 어긋남"""
    n, step = a.grid, a.step
    offs = (np.arange(n) - (n - 1) / 2) * step
    lid = lidar_pos(pose)
    M = np.full((n, n), np.nan)
    print(f"\n거리 지도 {n}×{n}, {step}° 간격 (행: 위→아래, 열: 왼쪽→오른쪽, 화면 기준). 단위 m, '-' = 반사 없음")
    for iy, oy in enumerate(offs):
        cols = range(n) if iy % 2 == 0 else range(n - 1, -1, -1)
        for ix in cols:
            ox = offs[ix]
            uu, vv = undistort_px(u + K[0, 0] * math.tan(math.radians(ox)), v + K[1, 1] * math.tan(math.radians(oy)), K, D)
            d = rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3])
            res = aim_one(g, tf, cam + d * r_c, pose, 0.15)
            if res["r"] is not None:
                M[iy, ix] = res["r"]
    print("       " + " ".join(f"{o:+6.1f}" for o in offs))
    for iy, oy in enumerate(offs):
        print(f"{oy:+6.1f} " + " ".join("     -" if np.isnan(x) else f"{x:6.2f}" for x in M[iy]))
    uu, vv = undistort_px(u, v, K, D)
    exp = float(np.linalg.norm(cam + rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3]) * r_c - lid))
    with np.errstate(invalid="ignore"):
        hit = np.abs(M - exp) < max(0.15, 0.05 * exp)
    if hit.any():
        iy, ix = np.nonzero(hit)
        dx, dy = float(offs[ix].mean()), float(offs[iy].mean())
        print(f"\n목표({exp:.2f} m 근처)에 맞은 칸 {hit.sum()}개, 중심 = 오른쪽 {dx:+.2f}°, 아래 {dy:+.2f}°")
        print("→ 0 근처(±1° 안)면 정상. 크면 라이다가 그만큼 반대쪽을 보고 있음")
        if abs(dx) > 1.0:
            print("  좌우가 크게 어긋남: ROLL_SIGN, A8 pan 부호, LIDAR_OFS_B/CAM_OFS_B 좌우 값 순서로 확인")
        if abs(dy) > 1.0:
            print("  상하가 크게 어긋남: PITCH_SIGN, A8 tilt 부호, K(fy·주점), 장착 높이 순서로 확인")
        return dict(M=M, dx=dx, dy=dy)
    print(f"\n목표 거리({exp:.2f} m) 근처 칸 없음 → 격자를 넓히기 (--grid 9 --step 2) 또는 부호부터 확인 (signs, laser)")
    return dict(M=M, dx=None, dy=None)


# ================= scan =================
def cone_box(cone_ne, K, pan, tilt, yaw, cam):
    """가상 라바콘 → A8 상자 (x1, y1, x2, y2), 안 보이면 None"""
    c = np.array([cone_ne[0], cone_ne[1], 0.0])
    pts = [c + [rs.CONE_R0 * math.cos(q), rs.CONE_R0 * math.sin(q), 0.0] for q in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    pts.append(c + [0.0, 0.0, -rs.CONE_H])
    px = [project_px(p, K, pan, tilt, yaw, cam) for p in pts]
    if any(p is None for p in px):
        return None
    us, vs = [p[0] for p in px], [p[1] for p in px]
    return min(us), min(vs), max(us), max(vs)


def cmd_scan(a):
    need_move(a)
    K, D, wh = load_calib(a.calib)
    a8 = open_a8(a)
    pan, tilt = wait_a8(a8)
    pose = ground_pose(a)
    if a.box:
        x1, y1 = undistort_px(a.box[0], a.box[1], K, D)
        x2, y2 = undistort_px(a.box[2], a.box[3], K, D)
        box = (x1, y1, x2, y2)
    elif a.virtual_tf03 and a.cone:
        box = cone_box(a.cone[0], K, pan, tilt, pose[3], cam_pos(pose))
        if box is None:
            a8.close()
            sys.exit("가상 라바콘이 A8 화면에 안 보임 → --a8 PAN TILT 로 그쪽을 보게 하기")
        print(f"가상 라바콘 상자 (자동) ({box[0]:.0f}, {box[1]:.0f}) – ({box[2]:.0f}, {box[3]:.0f})")
    else:
        a8.close()
        sys.exit("--box x1 y1 x2 y2 필요 (snap 사진에서 라바콘 상자 픽셀). 가상이면 --virtual-tf03 --cone N E")
    if a.virtual_tf03 and not a.cone:
        a8.close()
        sys.exit("가상 TF03 scan 은 --cone N E 가 필요 (가상 장면에 라바콘)")
    att = (pose[1], pose[2], 0.0)
    g = start_bgc(a, att)
    tf = open_tf03(a, g, pose, scene_from_args(a))
    W, H = int(2 * K[0, 2] + 0.5), int(2 * K[1, 2] + 0.5)       # target_worker 와 같은 방식
    try:
        sc = rs.RoiScanner(g, tf, lambda t=None: pose, sweep_dps=a.sweep or None)
        res, recs = rs.run_roi_scan(sc, box, K, (W, H), pan, tilt, pose, -float(pose[0][2]))
    finally:
        try:
            park(g, att)
        finally:
            tf.close()
            close_bgc(g)
            a8.close()
    print(f"반사 {res['n_hit']}/{res['n_pts']}, 스캔 {res['scan_s']:.1f} s")
    if not res.get("ok"):
        print("실패:", res.get("why"))
        return res
    true_h = a.cam_h + rs.CAM_OFS_B[2] - rs.LIDAR_OFS_B[2]
    print(f"라바콘 (앞 {res['cone_ne'][0]:.2f}, 오른쪽 {res['cone_ne'][1]:.2f}) m, 꼭대기 {res['cone_top']:.2f} m, "
          f"수평 거리 {res['range_h']:.2f} m, 라이다 바닥높이 {res['agl_lidar']:.2f} m (줄자 {true_h:.2f})")
    ref = None
    if a.cone_dist:
        ref = a.cone_dist
    elif a.virtual_tf03 and a.cone:
        ref = math.hypot(*a.cone[0])
        e_ne = math.hypot(res["cone_ne"][0] - a.cone[0][0], res["cone_ne"][1] - a.cone[0][1])
        print(f"가상 라바콘 참값과 위치 차이 {e_ne:.2f} m")
        res["err_ne"] = e_ne
    if ref:
        e = res["range_h"] - ref
        res["pass"] = abs(e) <= max(0.3, 0.03 * ref)
        print(f"참값 {ref:.2f} m 와 수평 거리 차이 {e:+.2f} m → {'PASS' if res['pass'] else 'FAIL'}")
    return res


# ================= main =================
def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["snap", "signs", "laser", "aim", "scan"])
    ap.add_argument("--move", action="store_true", help="모터를 움직이는 명령 허용")
    ap.add_argument("--cam-h", type=float, help="A8 렌즈 중심 바닥 높이 [m]")
    ap.add_argument("--dist", type=float, help="aim: A8 렌즈 → 목표 거리 [m]")
    ap.add_argument("--uv", type=float, nargs=2, action="append", help="겨눌 픽셀 (여러 번 가능, 기본 = 주점 / laser 는 --points)")
    ap.add_argument("--points", type=int, default=5, help="laser: 1, 5, 9 점")
    ap.add_argument("--frac", type=float, default=0.3, help="laser: 점을 화면 반폭의 몇 배까지 벌릴지")
    ap.add_argument("--wall-dist", type=float, help="laser: 바닥 대신 기수 앞 벽 (렌즈 → 벽 수직 거리 [m]). 옆으로 겨누기 어려움")
    ap.add_argument("--frame-wait", type=float, default=0.8, help="laser: 짐벌 도달 뒤 영상 기다림 [s] (RTSP 지연)")
    ap.add_argument("--box", type=float, nargs=4, help="scan: 라바콘 상자 x1 y1 x2 y2 [픽셀]")
    ap.add_argument("--cone", type=float, nargs=2, action="append", metavar=("N", "E"), help="가상 라바콘 (기체 중심 기준 앞, 오른쪽 [m])")
    ap.add_argument("--cone-dist", type=float, help="scan: 기체 중심 → 라바콘 중심 수평 거리 [m]")
    ap.add_argument("--virtual-tf03", action="store_true", help="TF03 대신 가상 TF03 (라이다 없이)")
    ap.add_argument("--target-r", type=float, default=0.15, help="aim 가상: 목표 원판 반지름 [m]")
    ap.add_argument("--a8", type=float, nargs=2, metavar=("PAN", "TILT"), help="A8 을 먼저 이 각도로 (오른쪽 +, 아래 +)")
    ap.add_argument("--grid", type=int, default=0, help="aim: N×N 거리 지도")
    ap.add_argument("--step", type=float, default=1.0, help="aim --grid 간격 [deg]")
    ap.add_argument("--sec", type=float, default=1.0, help="aim: TF03 모으는 시간 [s]")
    ap.add_argument("--sweep", type=float, default=40.0, help="scan: 연속 스윕 속도 [deg/s] (0 = 점마다 멈춤)")
    ap.add_argument("--roll", type=float, default=0.0, help="기체 롤 [deg] (놓인 곳이 기울었으면, 오른쪽 아래 +)")
    ap.add_argument("--pitch", type=float, default=0.0, help="기체 피치 [deg] (기수 위 +)")
    ap.add_argument("--step-wait", action="store_true", help="signs: 단계마다 Enter 기다림")
    ap.add_argument("--calib", default=os.path.join(HERE, "gimbal_calib.yaml"))
    ap.add_argument("--a8-ip", default="192.168.144.25")
    ap.add_argument("--rtsp", default="rtsp://192.168.144.25:8554/main.264")
    ap.add_argument("--bgc-port")
    ap.add_argument("--tf03-port")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    if a.action in ("laser", "aim", "scan") and a.cam_h is None:
        sys.exit("--cam-h (A8 렌즈 바닥 높이, 줄자) 필요")
    return {"snap": cmd_snap, "signs": cmd_signs, "laser": cmd_laser, "aim": cmd_aim, "scan": cmd_scan}[a.action](a)


if __name__ == "__main__":
    main()
