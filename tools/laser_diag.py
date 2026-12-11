# aim_check.py laser, started like aim_wait.py (2.40b8: no early MOTORS_ON, wait for steady readback), plus:
#   - BGC speed 30 deg/s instead of 60 (the 60 deg/s run on 2026-12-06 shook between points);
#   - the laser dot is searched only within --win px (default 250 px ~ 13 deg) of the target pixel; the first run found
#     a fixed spot near the image bottom (~495, 1015) for 8 of 9 points while the real dot moved on the floor;
#   - per point prints the window peak and the 3 biggest peaks of the whole difference image (to see distractors);
#   - a fresh 'no dot' reference (beam parked straight down) right before every point (default; --one-ref = old way).
#     With one reference at the start, the 2nd run drifted: whole-image changes grew 85 -> 225 and different targets
#     got the same 'dot'.
#   - --align: put the laser dot on the image center (principal point, or the first --uv): aim, find the dot, move the
#     aimed pixel by the miss, repeat until the dot is within --tol deg twice in a row. Then hold (--hold s) with the
#     live page's buttons / arrow keys to nudge 0.2 or 1 deg by hand; 'done' ends. Prints the laser-camera offset.
#   - --bgc-port socket://127.0.0.1:5555 : BGC on the laptop (tools/bgc_tcp_bridge.py) through ssh -R.
# Saves no image. Changes no file. ★ moves the lidar gimbal and the A8 exactly like aim_check laser.
# Run from ~/rover_tracking:  python3 -B /tmp/laser_diag.py laser --cam-h 1.115 --a8 0 30 --points 9 --frac 0.25 --move
#   own options (removed before aim_check sees argv): --win PX, --speed DPS, --one-ref, --view PORT, --look S,
#   --preview S, --align, --tol DEG, --iters N, --hold S, --nframes N, --blur K, --min-peak V
import os
import queue
import signal
import sys
import threading
import time
from collections import deque
from urllib.parse import parse_qs, urlparse

import numpy as np

sys.path.insert(0, os.getcwd())
import aim_check as A
import lidar_hw as lh

argv = sys.argv[1:]


def pop_opt(name, default):
    if name in argv:
        i = argv.index(name)
        v = float(argv[i + 1])
        del argv[i:i + 2]
        return v
    return default


WIN = pop_opt("--win", 250.0)
SPEED = pop_opt("--speed", 30.0)
ONE_REF = "--one-ref" in argv          # old way: one reference picture at the start (drifted badly on 2026-12-06)
if ONE_REF:
    argv.remove("--one-ref")
VIEW = int(pop_opt("--view", 0))       # live A8 picture with marks, MJPEG on 127.0.0.1:VIEW (in memory only, never saved)
LOOK = pop_opt("--look", 0.0)          # extra seconds to stay aimed at each point (to look at the live picture)
PREVIEW = pop_opt("--preview", 0.0)    # >0: only show the live picture with the planned targets for this many seconds;
                                       #     opens no gimbal (A8 and lidar gimbal do not move, no --move needed)
ALIGN = "--align" in argv              # laser dot -> image center, then hold with manual nudge buttons
if ALIGN:
    argv.remove("--align")
TOL = pop_opt("--tol", 0.5)            # align: success when the dot is this close to the center [deg], twice in a row
ITERS = int(pop_opt("--iters", 6))     # align: tries
HOLD = pop_opt("--hold", 600.0)        # align: seconds to hold the result (manual nudge); 'done' button ends sooner
NF = int(pop_opt("--nframes", 6))      # align: frames averaged for the reference and for the dot picture
BLUR = int(pop_opt("--blur", 2))       # align: box blur half size [px] (aim_check uses 3; small dots got diluted)
MINP = pop_opt("--min-peak", 20.0)     # align: smallest dot score (--park-ref way)
PARKREF = "--park-ref" in argv         # align: old way (reference picture with the laser parked straight down)
if PARKREF:
    argv.remove("--park-ref")
WIG = pop_opt("--wig", 1.5)            # align (default way): aim alternates P and P + WIG deg down; the dot is a + / -
CYC = int(pop_opt("--cycles", 3))      #   pair WIG apart, scene drift and exposure changes cancel. CYC cycles averaged
def pop_opt2(name, default):
    if name in argv:
        i = argv.index(name)
        v = (float(argv[i + 1]), float(argv[i + 2]))
        del argv[i:i + 3]
        return v
    return default


START = pop_opt2("--start", (0.0, 0.0))  # align: first aim offset from the center [deg] right, down (e.g. last manual result)
FOLLOW = "--follow" in argv            # laser keeps on the image center while the A8 moves (page buttons move the A8)
if FOLLOW:
    argv.remove("--follow")
OFS = pop_opt2("--ofs", (0.0, 0.0))    # follow: aim offset found by --align [deg] right, down (at the start camera
                                       #   pose); turned into the laser's direction in the gimbal frame
MOUNT = pop_opt2("--mount", None)      # follow: laser direction in the gimbal frame [deg] right, down (the "좌우 .. 상하 .."
                                       #   values a follow run prints after hand nudges / fix); overrides --ofs
OFS_PAN = pop_opt("--ofs-pan", None)   # follow: A8 pan READING during the --align run that gave --ofs. For the same
                                       #   command the A8 reports a different pan after each power-up (2026-12-06: -2.2,
                                       #   -2.0, +0.1, +0.6 for command 0), so pan is used relative to this run's start
                                       #   reading: pan - (pan0 - OFS_PAN). Without it a +2.8 deg bias aims ~2 deg off.
RANGE =(-40.0, 35.0, 0.0, 90.0)       # follow: tested joint range (roll min, max, pitch min, max); outside -> laser waits
CHECKWAIT = pop_opt("--check-wait", 3.0)  # follow check: wait after each wiggle move before grabbing [s]. The first check
                                       #   measures the video lag and then waits max(this, lag + 0.6 s). (Measured 0.51 s on
                                       #   2026-12-06, so lag did NOT cause the flipped +/- pair seen then.)


def pop_str(name, default):
    if name in argv:
        i = argv.index(name)
        v = argv[i + 1]
        del argv[i:i + 2]
        return v
    return default


CONE = "--cone" in argv                # follow + YOLO: the A8 turns to the detected cone, the laser aims at it (--follow
if CONE:                               #   is implied). Page: cone tracking on/off; camera buttons switch it off.
    argv.remove("--cone")
    FOLLOW = True
MODEL = pop_str("--model", "models/cone_detector_v3_roverneg.engine")   # cone: YOLO weights (ultralytics)
CONF = pop_opt("--conf", 0.4)          # cone: smallest YOLO confidence
LAG = pop_opt("--lag", 0.35)           # cone: video delay [s]; the A8 angle at (frame arrival - LAG) is used for the
                                       #   detected pixel (A8 video ~0.31 s measured 2026-12-06)
CAM_GAIN = pop_opt("--cam-gain", 0.6)  # cone: share of the camera error corrected per new detection (1 = jump at once)
CAM_DEAD = pop_opt("--cam-dead", 0.7)  # cone: camera does not move while the cone is within this many deg of the aim
CONE_PT = pop_str("--cone-pt", "center")   # cone: laser aims at the box 'center' or 'bottom' (cone base on the floor)
if (ALIGN or FOLLOW) and not VIEW:
    VIEW = 8090
signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))     # kill -> finally blocks still park and release

# ---------------- live view (nothing written to disk) ----------------
_view = {"src": None, "K": None, "pts": [], "tgt": None, "dot": None, "msg": "starting", "ko": "시작 중",
         "rings": (1.0, 2.0)}
_cmdq = queue.Queue(maxsize=20)
CMDS = {"L1", "R1", "U1", "D1", "L2", "R2", "U2", "D2", "find", "auto", "done",
        "CL1", "CR1", "CU1", "CD1", "CL2", "CR2", "CU2", "CD2", "home", "demo", "stop", "fix", "cone_on", "cone_off"}


def status(en, ko):
    _view["msg"], _view["ko"] = en, ko


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>A8 live</title><style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif}
#bar{padding:6px;display:flex;flex-wrap:wrap;gap:6px;align-items:center}
button{font-size:16px;padding:6px 12px;background:#333;color:#eee;border:1px solid #666;border-radius:4px;cursor:pointer}
button:hover{background:#555} #st{padding:4px 6px;font-size:18px;color:#ff6} #ack{color:#8c8;font-size:13px}
.k{color:#999;font-size:13px;padding:0 6px 4px}
</style></head><body>
<div id="st">...</div>
<div id="bar">
 <b>레이저 옮기기</b>
 <button onclick="c('L1')">&larr; 0.2&deg;</button><button onclick="c('R1')">&rarr; 0.2&deg;</button>
 <button onclick="c('U1')">&uarr; 0.2&deg;</button><button onclick="c('D1')">&darr; 0.2&deg;</button>
 <span style="width:12px"></span>
 <button onclick="c('L2')">&larr; 1&deg;</button><button onclick="c('R2')">&rarr; 1&deg;</button>
 <button onclick="c('U2')">&uarr; 1&deg;</button><button onclick="c('D2')">&darr; 1&deg;</button>
 <span style="width:12px"></span>
 <button onclick="c('find')">점 다시 찾기</button><button onclick="c('auto')">자동 맞춤 다시</button>
 <button onclick="c('done')" style="background:#633">끝</button> <span id="ack"></span>
</div>
<div class="k">흰 십자 = 화면 중심 · 초록 원 = 목표 (작은 원 = 허용 오차) · 분홍 X = 프로그램이 찾은 레이저 점 · 키보드 화살표 = 0.2&deg;, Shift+화살표 = 1&deg; · 영상은 저장 안 함</div>
<img src="/stream" style="width:100%">
<script>
function c(k){fetch('/cmd?k='+k).then(r=>r.text()).then(t=>{document.getElementById('ack').textContent=t}).catch(()=>{document.getElementById('ack').textContent='연결 끊김'})}
document.addEventListener('keydown',e=>{const m={ArrowLeft:'L',ArrowRight:'R',ArrowUp:'U',ArrowDown:'D'}[e.key];if(m){e.preventDefault();c(m+(e.shiftKey?'2':'1'))}});
setInterval(()=>{fetch('/status').then(r=>r.text()).then(t=>{document.getElementById('st').textContent=t}).catch(()=>{})},700);
</script></body></html>"""

PAGE_FOLLOW = PAGE.replace(
    PAGE[PAGE.index('<div id="bar">'):PAGE.index('<div class="k">')],
    """<div id="bar">
 <b>카메라 움직이기 (레이저가 따라감)</b>
 <button onclick="c('CL1')">&larr; 2&deg;</button><button onclick="c('CR1')">&rarr; 2&deg;</button>
 <button onclick="c('CU1')">&uarr; 2&deg;</button><button onclick="c('CD1')">&darr; 2&deg;</button>
 <span style="width:12px"></span>
 <button onclick="c('CL2')">&larr; 10&deg;</button><button onclick="c('CR2')">&rarr; 10&deg;</button>
 <button onclick="c('CU2')">&uarr; 10&deg;</button><button onclick="c('CD2')">&darr; 10&deg;</button>
 <span style="width:12px"></span>
 <br><b>레이저를 십자에 맞추기</b>
 <button onclick="c('L1')">&larr; 0.2&deg;</button><button onclick="c('R1')">&rarr; 0.2&deg;</button>
 <button onclick="c('U1')">&uarr; 0.2&deg;</button><button onclick="c('D1')">&darr; 0.2&deg;</button>
 <span style="width:12px"></span>
 <button onclick="c('L2')">&larr; 1&deg;</button><button onclick="c('R2')">&rarr; 1&deg;</button>
 <button onclick="c('U2')">&uarr; 1&deg;</button><button onclick="c('D2')">&darr; 1&deg;</button>
 <br>
 <button onclick="c('home')">처음 자세</button><button onclick="c('demo')" style="background:#363">자동 시연</button>
 <button onclick="c('stop')">시연 멈춤</button>
 <span style="width:12px"></span>
 <button onclick="c('find')">오차 재기</button><button onclick="c('fix')">여기서 다시 맞추기</button>
 <button onclick="c('done')" style="background:#633">끝</button> <span id="ack"></span>
</div>
""").replace("키보드 화살표 = 0.2&deg;, Shift+화살표 = 1&deg;", "키보드 화살표 = 카메라 2&deg;, Shift+화살표 = 10&deg;"
             ).replace("c(m+(e.shiftKey?'2':'1'))", "c('C'+m+(e.shiftKey?'2':'1'))")

PAGE_CONE = PAGE_FOLLOW.replace(
    "<b>카메라 움직이기 (레이저가 따라감)</b>",
    """<b>라바콘 따라가기</b> <button onclick="c('cone_on')" style="background:#363">켜기</button>
 <button onclick="c('cone_off')">끄기</button><br>
 <b>카메라 움직이기 (누르면 라바콘 따라가기 꺼짐)</b>""").replace(
    "분홍 X = 프로그램이 찾은 레이저 점", "주황 네모 = YOLO가 찾은 라바콘 · 분홍 X = 프로그램이 찾은 레이저 점")


def render():
    import math
    import cv2
    src = _view["src"]
    if src is None:
        return None
    with src.cv:
        f = src.frame
    if f is None:
        return None
    f = f.copy()
    K = _view["K"]
    if K is not None:
        fx, cx, cy = K[0, 0], int(round(K[0, 2])), int(round(K[1, 2]))
        cv2.line(f, (cx - 40, cy), (cx + 40, cy), (255, 255, 255), 2)
        cv2.line(f, (cx, cy - 40), (cx, cy + 40), (255, 255, 255), 2)
        ra, rb = (max(3, int(round(fx * math.tan(math.radians(x))))) for x in _view["rings"])
        for (u, v) in _view["pts"]:
            cv2.circle(f, (int(round(u)), int(round(v))), 8, (200, 200, 200), 2)
        t = _view["tgt"]
        if t is not None:
            p = (int(round(t[0])), int(round(t[1])))
            cv2.circle(f, p, ra, (0, 255, 0), 3)                      # 1 deg (align: --tol)
            cv2.circle(f, p, rb, (0, 200, 255), 2)                    # 2 deg (align: 1 deg)
            cv2.drawMarker(f, p, (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
    d = _view["dot"]
    if d is not None:
        cv2.drawMarker(f, (int(round(d[0])), int(round(d[1]))), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 40, 3)
    b = _view.get("box")
    if b is not None:                                          # cone: YOLO box (x1, y1, x2, y2, conf)
        cv2.rectangle(f, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 140, 255), 4)
        cv2.putText(f, f"{b[4]:.2f}", (int(b[0]), max(30, int(b[1]) - 10)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 140, 255), 3)
    small = cv2.resize(f, (f.shape[1] // 2, f.shape[0] // 2))
    cv2.putText(small, _view["msg"].encode("ascii", "replace").decode(), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return buf.tobytes() if ok else None


def start_view(port):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _text(self, body, ctype="text/plain; charset=utf-8"):
            b = body.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            path = urlparse(self.path)
            if path.path == "/":
                return self._text(PAGE_CONE if CONE else PAGE_FOLLOW if FOLLOW else PAGE, "text/html; charset=utf-8")
            if path.path == "/status":
                return self._text(_view["ko"])
            if path.path == "/cmd":
                k = (parse_qs(path.query).get("k") or [""])[0]
                if not (ALIGN or FOLLOW):
                    return self._text("이 모드에서는 버튼이 안 됨 (--align, --follow 일 때만)")
                if k not in CMDS:
                    return self._text("모르는 버튼")
                try:
                    _cmdq.put_nowait(k)
                except queue.Full:
                    return self._text("밀린 명령이 많음 - 잠시 뒤에")
                return self._text(f"받음: {k}")
            if path.path != "/stream":
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    jpg = render()
                    if jpg is not None:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.25)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"A8 화면 공유 시작: 젯슨 127.0.0.1:{port} (저장 안 함)", flush=True)


_orig_open_frames = A.open_frames


def open_frames(a):
    src = _orig_open_frames(a)
    _view["src"] = src
    if VIEW:
        start_view(VIEW)
    return src


def open_bgc(port, att_fn, speed_dps=None):
    import serial
    g = lh.BgcLidarGimbal.__new__(lh.BgcLidarGimbal)
    if port.startswith("socket://"):          # BGC on the laptop (bgc_tcp_bridge.py) through ssh -R
        s = serial.serial_for_url(port, baudrate=115200, timeout=0.02)
    else:
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.02
        s.dtr = False
        s.rts = False
        s.open()
    time.sleep(0.3)
    s.reset_input_buffer()
    g.ser, g.att_fn, g.speed = s, att_fn, SPEED
    g.lock = threading.Lock()
    g.h = None
    g._guess = (0.0, 45.0)
    g.stop = False
    threading.Thread(target=g._poll, args=(50,), daemon=True).start()
    return g


def start_bgc(a, att):
    p = a.bgc_port or A.conf("BGC")
    if not p:
        sys.exit("BGC 포트 모름 → lidar_ports.conf 또는 --bgc-port")
    t0 = time.time()
    g = open_bgc(p, lambda: att)
    print(f"BGC 시작 대기 (명령 안 보냄)... 속도 {SPEED:.0f}°/s, 점 찾기 창 반지름 {WIN:.0f} px", flush=True)
    hist, steady_since = deque(), None
    while True:
        if time.time() - t0 > 25.0:
            A.close_bgc(g)
            sys.exit("25 s 안에 BGC 되읽기가 안정되지 않음 → 중단 (자세 명령 안 보냄). 12 V·보드 확인")
        time.sleep(0.02)
        h = g.horizon()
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
    print(f"BGC 준비 {time.time() - t0:.1f} s: 되읽기 롤 {h[0]:+.2f} 피치(아래+) {h[1]:+.2f}", flush=True)
    return g


_pts, _last = [], [None]
_orig_lp, _orig_und, _orig_find = A.laser_points, A.undistort_px, A.find_dot


def laser_points(K, wh, n, frac):
    p = _orig_lp(K, wh, n, frac)
    _pts[:] = [tuple(map(float, q)) for q in p]
    _view["K"], _view["pts"] = K, list(_pts)
    return p


def undistort_px(u, v, K, D):
    # cmd_laser calls this first with the target pixel (exactly a laser_points entry), later with the dot
    if any(abs(u - q[0]) < 1e-9 and abs(v - q[1]) < 1e-9 for q in _pts):
        _last[0] = (float(u), float(v))
    return _orig_und(u, v, K, D)


def diff_score(cur, ref):
    s = np.maximum(cur[0] - ref[0], 0) + 0.3 * np.maximum(cur[1] - ref[1], 0)
    return A._box_blur(s, 3)


def find_dot(cur, ref, min_peak=25.0):
    s = diff_score(cur, ref)
    g = s.copy()
    peaks = []
    for _ in range(3):
        iy, ix = np.unravel_index(int(np.argmax(g)), g.shape)
        peaks.append((ix, iy, float(g[iy, ix])))
        g[max(0, iy - 60):iy + 61, max(0, ix - 60):ix + 61] = 0
    tgt = _last[0]
    if tgt is None:
        return _orig_find(cur, ref, min_peak)
    H, W = s.shape
    yy, xx = np.ogrid[0:H, 0:W]
    mask = (xx - tgt[0]) ** 2 + (yy - tgt[1]) ** 2 <= WIN ** 2
    sw = np.where(mask, s, 0.0)
    iy, ix = np.unravel_index(int(np.argmax(sw)), sw.shape)
    top = float(sw[iy, ix])
    sw2 = sw.copy()
    sw2[max(0, iy - 30):iy + 31, max(0, ix - 30):ix + 31] = 0
    iy2, ix2 = np.unravel_index(int(np.argmax(sw2)), sw2.shape)
    print(f"    [진단] 목표 ({tgt[0]:.0f},{tgt[1]:.0f}) | 창 안 1위 ({ix},{iy}) {top:.0f}, 2위 ({ix2},{iy2}) {sw2[iy2, ix2]:.0f} | 전체 상위 "
          + ", ".join(f"({a},{b}) {c:.0f}" for a, b, c in peaks), flush=True)
    cur_m = (np.where(mask, cur[0], ref[0]), np.where(mask, cur[1], ref[1]))    # outside the window: no difference
    return _orig_find(cur_m, ref, min_peak)


def cmd_laser_pp(a):
    """aim_check.cmd_laser, but a fresh 'no dot' reference (beam parked straight down) right before every point"""
    import math
    if PREVIEW > 0:
        K, D, wh = A.load_calib(a.calib)
        A.laser_points(K, wh, a.points, a.frac)          # draw the planned targets (grey circles)
        src = A.open_frames(a)
        _view["msg"] = "PREVIEW only - gimbals do not move. grey circles = planned targets"
        print(f"미리보기 {PREVIEW:.0f} s (짐벌 안 움직임)", flush=True)
        try:
            time.sleep(PREVIEW)
        finally:
            _view["src"] = None
            src.release()
        print("미리보기 끝", flush=True)
        return dict(ok=None, rows=[], msgs=[])
    A.need_move(a)
    K, D, wh = A.load_calib(a.calib)
    a8 = A.open_a8(a)
    pan, tilt = A.wait_a8(a8)
    pose = A.ground_pose(a)
    cam = A.cam_pos(pose)
    att = (pose[1], pose[2], 0.0)
    print(f"A8 pan {pan:+.1f}° tilt {tilt:.1f}° | 카메라 바닥 높이 {-cam[2]:.2f} m | 점마다 기준 화면 새로 (레이저 바로 아래)", flush=True)
    src = A.open_frames(a)
    _view["msg"] = "waiting for lidar gimbal start (~9 s)"
    g = A.start_bgc(a, att)
    rows = []
    try:
        pts = [tuple(p) for p in a.uv] if a.uv else A.laser_points(K, wh, a.points, a.frac)
        print(f"\n{'목표 픽셀':>14} | {'레이저 점':>14} | 좌우 오차  상하 오차 [deg] | 관절 롤·피치", flush=True)
        for k, (u, v) in enumerate(pts, 1):
            _view["tgt"], _view["dot"] = (u, v), None
            _view["msg"] = f"point {k}/{len(pts)}: reference (laser straight down)"
            uu, vv = A.undistort_px(u, v, K, D)
            d = A.rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3])
            if a.wall_dist:
                t = a.wall_dist / d[0] if d[0] > 0.05 else None
            else:
                t = -cam[2] / d[2] if d[2] > 0.02 else None
            if t is None:
                print(f"({u:6.0f},{v:5.0f}) | 이 픽셀 광선은 바닥/벽을 안 만남 → 건너뜀", flush=True)
                continue
            tgt = cam + d * t
            (ph, th), jt, clipped = A.rs.aim_command(tgt, pose)
            A.park(g, att)                               # fresh reference: dot under the drone, out of the picture
            time.sleep(a.frame_wait)
            ref = A.grab_mean(src, 3)
            _view["msg"] = f"point {k}/{len(pts)}: aiming at the green circle"
            g.command(ph, th)
            j, ts = A.settle(g, jt)
            time.sleep(a.frame_wait)                     # RTSP delay
            cur = A.grab_mean(src, 3)
            dot = None if (cur is None or ref is None) else A.find_dot(cur, ref)
            _view["dot"] = dot
            tag = " ★한계" if clipped else ("" if ts is not None else " ★도달못함")
            if LOOK > 0:
                _view["msg"] = (f"point {k}/{len(pts)}: holding {LOOK:.0f} s - look for the laser dot"
                                + ("" if dot is None else " (magenta X = program's dot)"))
                time.sleep(LOOK)
            if dot is None:
                print(f"({u:6.0f},{v:5.0f}) | {'점 못 찾음':>14} |                          | {jt[0]:+6.1f} {jt[1]:5.1f}{tag}", flush=True)
                rows.append(dict(u=u, v=v, dot=None))
                continue
            du, dv = A.undistort_px(dot[0], dot[1], K, D)
            ah = math.degrees(math.atan((uu - K[0, 2]) / K[0, 0]))
            av = math.degrees(math.atan((vv - K[1, 2]) / K[1, 1]))
            eh = math.degrees(math.atan((du - K[0, 2]) / K[0, 0])) - ah
            ev = math.degrees(math.atan((dv - K[1, 2]) / K[1, 1])) - av
            rows.append(dict(u=u, v=v, dot=dot, ah=ah, av=av, eh=eh, ev=ev, jt=jt, clipped=clipped))
            print(f"({u:6.0f},{v:5.0f}) | ({dot[0]:6.0f},{dot[1]:5.0f}) | {eh:+8.2f}  {ev:+8.2f}        | {jt[0]:+6.1f} {jt[1]:5.1f}{tag}", flush=True)
    finally:
        _view["tgt"], _view["dot"], _view["msg"] = None, None, "done - laser parked straight down"
        try:
            A.park(g, att)
        finally:
            A.close_bgc(g)
            _view["src"] = None
            src.release()
            a8.close()
    found = [r for r in rows if r.get("dot") is not None]
    good = [r for r in found if not r.get("clipped")]
    print()
    if len(good) < len(found):
        print(f"[주의] 관절 한계에 걸린 {len(found) - len(good)}개 점은 판정에서 뺌")
    if not good:
        print("FAIL: 레이저 점을 하나도 못 찾음 → 레이저 켜짐·바닥이 화면 안·밝기 확인")
        return dict(ok=False, rows=rows, msgs=["점 없음"])
    if len(good) < len(rows):
        print(f"[주의] {len(rows) - len(good)}개 점은 못 찾음")
    ok, msgs = A.judge_laser(good)
    for m in msgs:
        print(m)
    return dict(ok=ok, rows=rows, msgs=msgs)


def find_dot_c(cur, ref, c):
    """align: dot near pixel c (within WIN px), with a smaller blur than aim_check and a noise check.
    -> ((u, v, score) or None, text)"""
    s = np.maximum(cur[0] - ref[0], 0) + 0.3 * np.maximum(cur[1] - ref[1], 0)
    H, W = s.shape
    x0, x1 = int(max(0, c[0] - WIN)), int(min(W, c[0] + WIN + 1))
    y0, y1 = int(max(0, c[1] - WIN)), int(min(H, c[1] + WIN + 1))
    sub = s[y0:y1, x0:x1]
    if BLUR > 0:
        sub = A._box_blur(sub, BLUR)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    inside = (xx - c[0]) ** 2 + (yy - c[1]) ** 2 <= WIN ** 2
    sw = np.where(inside, sub, 0.0)
    iy, ix = np.unravel_index(int(np.argmax(sw)), sw.shape)
    peak = float(sw[iy, ix])
    noise = float(np.percentile(sub[inside], 99.5))
    sw2 = sw.copy()
    sw2[max(0, iy - 25):iy + 26, max(0, ix - 25):ix + 26] = 0
    iy2, ix2 = np.unravel_index(int(np.argmax(sw2)), sw2.shape)
    second = float(sw2[iy2, ix2])
    txt = (f"점수 {peak:.0f} (잡음 {noise:.0f}, 2위 {second:.0f} @({ix2 + x0},{iy2 + y0}))")
    if peak < max(MINP, 3.0 * noise) or second > 0.7 * peak:
        return None, txt + " → 확실하지 않음"
    py0, px0 = max(0, iy - 15), max(0, ix - 15)
    w = sub[py0:iy + 16, px0:ix + 16]
    w = np.where(w > 0.5 * peak, w, 0.0)
    wy, wx = np.mgrid[py0:py0 + w.shape[0], px0:px0 + w.shape[1]]
    return (float((wx * w).sum() / w.sum()) + x0, float((wy * w).sum() / w.sum()) + y0, peak), txt


def find_dot_wig(pa, pb, c, dpx):
    """wiggle way: pa / pb = (redness, brightness) means with the aim at P and at P + dpx px down.
    The dot is a + blob in pa-pb with a - blob about dpx px below it. -> ((u, v, score) or None, text)"""
    import cv2
    D = (pa[0] - pb[0]) + 0.3 * (pa[1] - pb[1])
    H, W = D.shape
    m = int(dpx) + 30
    x0, x1 = int(max(0, c[0] - WIN)), int(min(W, c[0] + WIN + 1))
    y0, y1 = int(max(0, c[1] - WIN)), int(min(H, c[1] + WIN + m + 1))
    sub = D[y0:y1, x0:x1].astype(np.float32)
    P = A._box_blur(np.maximum(sub, 0), BLUR).astype(np.float32)
    N = A._box_blur(np.maximum(-sub, 0), BLUR).astype(np.float32)
    r = max(4, int(0.3 * dpx))
    d = int(round(dpx))
    yy, xx = np.mgrid[y0:y1, x0:x1]
    inside = (xx - c[0]) ** 2 + (yy - c[1]) ** 2 <= WIN ** 2

    def pair(At, Bt):                     # At: blob where the dot is at A, Bt: blob where it is at B (~dpx lower)
        Bd = cv2.dilate(Bt, np.ones((2 * r + 1, 2 * r + 1), np.uint8))  # the B blob may land a little off sideways
        Bs = np.zeros_like(Bd)            # Bs(y) = max Bd(y + s), s = 0.7..2.5 dpx (real moves were 1.1-2.3 dpx)
        for s in range(max(1, int(0.7 * d)), int(2.5 * d) + 1, 2):
            Bs[:-s, :] = np.maximum(Bs[:-s, :], Bd[s:, :])
        S = np.minimum(At, Bs)
        Sw = np.where(inside, S, 0.0)
        iy, ix = np.unravel_index(int(np.argmax(Sw)), Sw.shape)
        peak = float(Sw[iy, ix])
        noise = float(np.percentile(S[inside], 99.5))
        S2 = Sw.copy()                    # 2nd best: away from the dot AND from its own B partner below it
        S2[max(0, iy - 25):iy + int(2.5 * d) + 26, max(0, ix - 25):ix + 26] = 0
        iy2, ix2 = np.unravel_index(int(np.argmax(S2)), S2.shape)
        return peak, noise, float(S2[iy2, ix2]), iy, ix, iy2, ix2

    # Normal: the dot is redder than the floor -> + blob at A, - blob below. 2026-12-06 afternoon the dot was
    # saturated white on a reddish floor (redness R - (G+B)/2 drops there) -> the signs flip: - at A, + below.
    cand = [(pair(P, N), P, ""), (pair(N, P), N, " (점이 바닥보다 덜 빨감: 부호 반대로 찾음)")]
    (peak, noise, second, iy, ix, iy2, ix2), Aimg, note = max(cand, key=lambda t: t[0][0] / max(t[0][1], 1.0))
    Pw, Nw = np.where(inside, P, 0.0), np.where(inside, N, 0.0)               # diagnostics: + and - blobs alone
    py_, px_ = np.unravel_index(int(np.argmax(Pw)), Pw.shape)
    ny_, nx_ = np.unravel_index(int(np.argmax(Nw)), Nw.shape)
    txt = (f"점수 {peak:.1f} @({ix + x0},{iy + y0}) (잡음 {noise:.1f}, 2위 {second:.1f} @({ix2 + x0},{iy2 + y0}))"
           f" [+최대 {Pw[py_, px_]:.0f} @({px_ + x0},{py_ + y0}), -최대 {Nw[ny_, nx_]:.0f} @({nx_ + x0},{ny_ + y0})]" + note)
    if peak < max(4.0, 2.0 * noise) or second > 0.6 * peak:     # 99.5 % noise is a high tail, so 2x + unique peak
        return None, txt + " → 확실하지 않음"
    py0, px0 = max(0, iy - 15), max(0, ix - 15)
    w = Aimg[py0:iy + 16, px0:ix + 16]
    w = np.where(w > 0.5 * w.max(), w, 0.0)
    wy, wx = np.mgrid[py0:py0 + w.shape[0], px0:px0 + w.shape[1]]
    return (float((wx * w).sum() / w.sum()) + x0, float((wy * w).sum() / w.sum()) + y0, peak), txt


def cmd_align(a):
    """laser dot -> image center (principal point, or the first --uv). Aim, find the dot, shift the aimed pixel by the
    miss, again; success = within TOL twice in a row. Then hold HOLD s: live-page buttons nudge by hand, 'done' ends."""
    import math
    A.need_move(a)
    K, D, wh = A.load_calib(a.calib)
    u0, v0 = (float(a.uv[0][0]), float(a.uv[0][1])) if a.uv else (float(K[0, 2]), float(K[1, 2]))
    fx, fy = float(K[0, 0]), float(K[1, 1])
    _view["K"], _view["pts"], _view["tgt"], _view["rings"] = K, [], (u0, v0), (TOL, 1.0)
    a8 = A.open_a8(a)
    pan, tilt = A.wait_a8(a8)
    pose = A.ground_pose(a)
    cam = A.cam_pos(pose)
    att = (pose[1], pose[2], 0.0)
    how = (f"기준=레이저 아래로, {NF}장 평균" if PARKREF else f"흔들기 {WIG}° 아래 × {CYC}회, {NF}장씩")
    print(f"A8 pan {pan:+.1f}° tilt {tilt:.1f}° | 카메라 바닥 높이 {-cam[2]:.2f} m | 목표 = 화면 중심 픽셀 ({u0:.0f},{v0:.0f})"
          f" | 허용 {TOL:.2f}° | 점 찾기: {how}, 흐림 {BLUR}, 창 {WIN:.0f} px | 시작 조준 좌우 {START[0]:+.2f}° 상하 {START[1]:+.2f}°",
          flush=True)
    src = A.open_frames(a)
    status("waiting for lidar gimbal start", "라이다 짐벌 시작 기다리는 중 (약 10초)")
    g = A.start_bgc(a, att)
    st = {"au": u0 + fx * math.tan(math.radians(START[0])), "av": v0 + fy * math.tan(math.radians(START[1])),
          "jt": None, "clipped": False, "ok": False}
    MAXOFF = fx * math.tan(math.radians(15.0))
    dpx = fy * math.tan(math.radians(WIG))

    def deg(du, dv):
        return math.degrees(math.atan(du / fx)), math.degrees(math.atan(dv / fy))

    def aim(au, av, remember=True):
        uu, vv = _orig_und(au, av, K, D)
        d = A.rs.pixel_ray_world(uu, vv, K, pan, tilt, pose[3])
        if a.wall_dist:
            t = a.wall_dist / d[0] if d[0] > 0.05 else None
        else:
            t = -cam[2] / d[2] if d[2] > 0.02 else None
        if t is None:
            return False
        (ph, th), jt, clipped = A.rs.aim_command(cam + d * t, pose)
        g.command(ph, th)
        A.settle(g, jt)
        if remember:
            st.update(au=au, av=av, jt=jt, clipped=clipped)
        return True

    def measure(tag_en, tag_ko):
        if not PARKREF:
            return measure_wig(tag_en, tag_ko)
        status(f"{tag_en}: reference (laser parked straight down)", f"{tag_ko}: 기준 화면 (레이저를 바로 아래로)")
        _view["dot"] = None
        A.park(g, att)
        time.sleep(a.frame_wait)
        ref = A.grab_mean(src, NF, 3.0)
        status(f"{tag_en}: aiming, looking for the dot", f"{tag_ko}: 겨누고 레이저 점 찾는 중")
        if not aim(st["au"], st["av"]):
            return None, "이 픽셀 광선은 바닥을 안 만남"
        time.sleep(a.frame_wait)
        cur = A.grab_mean(src, NF, 3.0)
        if cur is None or ref is None:
            return None, "영상 없음"
        dot, txt = find_dot_c(cur, ref, (u0, v0))
        _view["dot"] = None if dot is None else dot[:2]
        return dot, txt

    def measure_wig(tag_en, tag_ko):
        _view["dot"] = None
        au, av = st["au"], st["av"]
        sa, sb = [], []
        for k in range(CYC):
            status(f"{tag_en}: wiggle {k + 1}/{CYC}", f"{tag_ko}: 레이저를 {WIG}° 위아래로 흔들며 점 찾는 중 ({k + 1}/{CYC})")
            for pos, acc in ((av, sa), (av + dpx, sb)):
                if not aim(au, pos, remember=(pos == av)):
                    return None, "이 픽셀 광선은 바닥을 안 만남"
                time.sleep(a.frame_wait)
                m = A.grab_mean(src, NF, 3.0)
                if m is None:
                    return None, "영상 없음"
                acc.append(m)
        aim(au, av)
        pa = (np.mean([x[0] for x in sa], 0), np.mean([x[1] for x in sa], 0))
        pb = (np.mean([x[0] for x in sb], 0), np.mean([x[1] for x in sb], 0))
        dot, txt = find_dot_wig(pa, pb, (u0, v0), dpx)
        _view["dot"] = None if dot is None else dot[:2]
        return dot, txt

    def auto(n_iter):
        good = miss = 0
        for it in range(1, n_iter + 1):
            dot, txt = measure(f"try {it}/{n_iter}", f"자동 {it}/{n_iter}")
            au, av = st["au"], st["av"]
            jt = st["jt"]
            jtx = "" if jt is None else f" | 관절 롤 {jt[0]:+.1f} 피치 {jt[1]:.1f}" + (" ★한계" if st["clipped"] else "")
            if dot is None:
                print(f"  {it}회: 겨눈 픽셀 ({au:.0f},{av:.0f}) → 점 못 찾음, {txt}{jtx}", flush=True)
                miss += 1
                if miss >= 2:
                    return False
                continue
            eu, ev = dot[0] - u0, dot[1] - v0
            eh, evd = deg(eu, ev)
            err = math.hypot(eh, evd)
            print(f"  {it}회: 겨눈 픽셀 ({au:.0f},{av:.0f}) → 점 ({dot[0]:.0f},{dot[1]:.0f}) {txt} | "
                  f"중심에서 좌우 {eh:+.2f}° 상하 {evd:+.2f}° (거리 {err:.2f}°){jtx}", flush=True)
            if err <= TOL:
                good += 1
                if good >= 2:
                    return True
                status(f"within {TOL} deg - checking once more", f"중심 {TOL}° 안 ({err:.2f}°) - 한 번 더 확인")
                continue
            good = 0
            nu = min(u0 + MAXOFF, max(u0 - MAXOFF, au - max(-WIN, min(WIN, eu))))
            nv = min(v0 + MAXOFF, max(v0 - MAXOFF, av - max(-WIN, min(WIN, ev))))
            st["au"], st["av"] = nu, nv
        return False

    def offset_txt():
        oh, ov = deg(st["au"] - u0, st["av"] - v0)
        return oh, ov, f"겨눈 픽셀을 중심에서 좌우 {oh:+.2f}° 상하 {ov:+.2f}° 옮김"

    try:
        print("\n자동 맞춤 시작 (회마다: " + ("레이저 아래로 → 기준 화면 → 겨눔" if PARKREF else f"겨눈 곳과 {WIG}° 아래를 번갈아 {CYC}번")
              + " → 점 찾기 → 어긋난 만큼 옮김)", flush=True)
        st["ok"] = auto(ITERS)
        aim(st["au"], st["av"])
        oh, ov, otxt = offset_txt()
        if st["ok"]:
            print(f"\n★ 정렬 성공: 레이저 점이 화면 중심 {TOL}° 안 (두 번 연속). {otxt}", flush=True)
            status("ALIGNED - laser dot on the image center", f"정렬 성공 ✔ 레이저 점이 화면 중심 {TOL}° 안. {otxt}. 버튼으로 미세 조정 가능, '끝' 누르면 마침")
        else:
            print(f"\n자동 맞춤 미완료 → 화면 공유 페이지의 버튼(또는 화살표 키)으로 레이저 점을 흰 십자에 맞춰 주세요. {otxt}", flush=True)
            status("not aligned automatically - use the buttons", f"자동 맞춤 미완료 - 버튼(화살표 키)으로 빨간 점을 흰 십자에 맞춰 주세요. {otxt}")
        while not _cmdq.empty():
            _cmdq.get_nowait()
        t_end = time.time() + HOLD
        print(f"유지 {HOLD:.0f} 초 (버튼으로 조정 가능, '끝' 누르면 마침)", flush=True)
        while time.time() < t_end:
            try:
                k = _cmdq.get(timeout=0.5)
            except queue.Empty:
                continue
            if k == "done":
                print("  '끝' 받음", flush=True)
                break
            if k[0] in "LRUD":
                step = fx * math.tan(math.radians(0.2 if k[1] == "1" else 1.0))
                du, dv = {"L": (-step, 0), "R": (step, 0), "U": (0, -step), "D": (0, step)}[k[0]]
                nu = min(u0 + MAXOFF, max(u0 - MAXOFF, st["au"] + du))
                nv = min(v0 + MAXOFF, max(v0 - MAXOFF, st["av"] + dv))
                _view["dot"] = None
                aim(nu, nv)
                oh, ov, otxt = offset_txt()
                print(f"  손 조정 {k}: {otxt}" + (" ★관절 한계" if st["clipped"] else ""), flush=True)
                status(f"manual {k}", f"손 조정 {k}: {otxt}" + (" ★관절 한계" if st["clipped"] else ""))
            elif k == "find":
                dot, txt = measure("check", "확인")
                aim(st["au"], st["av"])
                if dot is None:
                    print(f"  점 다시 찾기: 못 찾음, {txt}", flush=True)
                    status("check: no dot", f"점 못 찾음 ({txt})")
                else:
                    eh, evd = deg(dot[0] - u0, dot[1] - v0)
                    print(f"  점 다시 찾기: 중심에서 좌우 {eh:+.2f}° 상하 {evd:+.2f}° {txt}", flush=True)
                    status("check", f"점 확인: 중심에서 좌우 {eh:+.2f}° 상하 {evd:+.2f}° (거리 {math.hypot(eh, evd):.2f}°)")
            elif k == "auto":
                print("  자동 맞춤 다시", flush=True)
                st["ok"] = auto(ITERS) or st["ok"]
                aim(st["au"], st["av"])
                oh, ov, otxt = offset_txt()
                status("auto done", ("정렬 성공 ✔ " if st["ok"] else "자동 맞춤 미완료 - 버튼으로 맞춰 주세요. ") + otxt)
                while not _cmdq.empty():
                    _cmdq.get_nowait()
        oh, ov, otxt = offset_txt()
        jt = st["jt"]
        print(f"\n결과: {'자동 정렬 성공' if st['ok'] else '자동 정렬 안 됨 (손 조정 결과)'} | {otxt}"
              + ("" if jt is None else f" | 마지막 관절 롤 {jt[0]:+.2f} 피치 {jt[1]:.2f}"), flush=True)
        print(f"  = 레이저–카메라 보정값 (이 높이·거리에서): 좌우 {oh:+.2f}°, 상하 {ov:+.2f}°", flush=True)
    finally:
        _view["dot"] = None
        status("done - laser parked straight down", "끝 - 레이저를 바로 아래로 두고 제어권 반납")
        try:
            A.park(g, att)
        except Exception as e:
            print("park 실패:", e, flush=True)
        try:
            A.close_bgc(g)
        except Exception as e:
            print("BGC 닫기 실패:", e, flush=True)
        _view["src"] = None
        src.release()
        a8.close()
    return dict(ok=st["ok"], rows=[], msgs=[])


DEMO = [(0, 30), (-15, 30), (-15, 40), (0, 40), (15, 40), (15, 30), (0, 30), (0, 45), (0, 25), (0, 30)]  # A8 pan, tilt


def cmd_follow(a):
    """laser keeps on the image center while the A8 moves: read the A8 attitude, aim the lidar gimbal at the floor point
    under the image center (laser off-axis direction from the --align result --ofs). Page buttons move the A8;
    'demo' runs DEMO; 'find' measures the dot error here; 'fix' re-measures the laser direction here."""
    import math
    A.need_move(a)
    K, D, wh = A.load_calib(a.calib)
    u0, v0 = float(K[0, 2]), float(K[1, 2])
    fx, fy = float(K[0, 0]), float(K[1, 1])
    _view["K"], _view["pts"], _view["tgt"], _view["rings"] = K, [], (u0, v0), (0.5, 1.0)
    a8 = A.open_a8(a)
    pan0, tilt0 = A.wait_a8(a8)
    hist, t_w = [], time.time()                                # 2026-12-06: read -8.6 at start, +0.8 a minute later ->
    while time.time() - t_w < 12.0:                            # wait until the A8 really stopped (1.5 s within 0.2 deg)
        ang = a8.angles()
        if ang is not None:
            hist.append(ang)
            last = hist[-7:]
            if len(last) == 7 and max(abs(p[0] - last[-1][0]) + abs(p[1] - last[-1][1]) for p in last) < 0.2:
                break
        else:
            a8.request_attitude()
        time.sleep(0.25)
    if hist:
        pan0, tilt0 = hist[-1]
    print(f"A8 멈춤 확인 {time.time() - t_w:.1f} s (처음 읽기 {hist[0][0] if hist else float('nan'):+.1f} → {pan0:+.1f})",
          flush=True)
    cam_cmd = [float(a.a8[0]), float(a.a8[1])] if a.a8 else [round(pan0), round(tilt0)]
    home = tuple(cam_cmd)
    pose = A.ground_pose(a)
    cam = A.cam_pos(pose)
    att = (pose[1], pose[2], 0.0)
    R_att = A.rs.ry(pose[2]) @ A.rs.rx(pose[1])
    R_b = A.rs.R_wb(*pose[1:])
    Lp = np.asarray(pose[0]) + R_b @ A.rs.LIDAR_OFS_B          # lidar (laser) position, world

    # Error model: the laser beam is a FIXED direction m in the gimbal frame (nominal [1,0,0] = gimbal beam axis),
    # i.e. the pointer sits a few degrees off-axis in its holder. (A joint bias would fit the --align pose too, but
    # a 13 deg roll bias at pitch 30 means a different, wrong lateral shift once the pitch changes.)
    panb = 0.0 if OFS_PAN is None else pan0 - OFS_PAN           # this power-up's A8 pan reading bias vs the --align run

    def floor_pt(pan, tilt, u, v):                             # pan, tilt: A8 READINGS of this run
        uu, vv = _orig_und(u, v, K, D)
        d = A.rs.pixel_ray_world(uu, vv, K, pan - panb, tilt, pose[3])
        return None if d[2] <= 0.02 else cam + d * (-cam[2] / d[2])

    def body_dir(P):
        b = R_b.T @ (np.asarray(P) - Lp)
        return b / np.linalg.norm(b)

    mv = [np.array([1.0, 0.0, 0.0])]

    def solve(db):
        x = np.array(A.rs.joints_from_dir(db), float)          # nominal answer as the start
        f = None
        for _ in range(30):
            f = A.rs.R_bl(*x) @ mv[0] - db
            if np.linalg.norm(f) < 1e-10:
                break
            J = np.zeros((3, 2))
            for kk in range(2):
                dx = x.copy()
                dx[kk] += 1e-4
                J[:, kk] = (A.rs.R_bl(*dx) @ mv[0] - db - f) / 1e-4
            x -= np.linalg.lstsq(J, f, rcond=None)[0]
        return float(x[0]), float(x[1]), float(np.linalg.norm(f))

    def mount_txt():
        m = mv[0]
        return (f"레이저가 짐벌 축에서 좌우 {math.degrees(math.atan2(m[1], m[0])):+.2f}° "
                f"상하(아래+) {math.degrees(math.atan2(m[2], m[0])):+.2f}° 틀어짐")

    P0 = floor_pt(pan0, tilt0, u0, v0)
    P1 = floor_pt(pan0, tilt0, u0 + fx * math.tan(math.radians(OFS[0])), v0 + fy * math.tan(math.radians(OFS[1])))
    _, j1, _ = A.rs.aim_command(P1, pose)                      # what --align commanded when the dot sat on the center
    mv[0] = A.rs.R_bl(*j1).T @ body_dir(P0)
    if MOUNT is not None:
        m_ = np.array([1.0, math.tan(math.radians(MOUNT[0])), math.tan(math.radians(MOUNT[1]))])
        mv[0] = m_ / np.linalg.norm(m_)

    def want(pan, tilt, u=None, v=None):
        P = floor_pt(pan, tilt, u0 if u is None else u, v0 if v is None else v)
        if P is None:
            return None, "화면 중심이 바닥 밖"
        jr, jp, res = solve(body_dir(P))
        if res > 1e-3:
            return None, "레이저로 못 겨누는 방향"
        if not (RANGE[0] <= jr <= RANGE[1] and RANGE[2] <= jp <= RANGE[3]):
            return (jr, jp), f"레이저 관절 범위 밖 (롤 {jr:+.0f} 피치 {jp:.0f}) - 레이저 멈춤"
        return (jr, jp), ""

    demo_ok = [p for p in DEMO if want(p[0] + (pan0 - home[0]), p[1])[1] == ""]
    print(f"A8 pan {pan0:+.1f}° tilt {tilt0:.1f}° (명령 {home[0]:+.0f}, {home[1]:.0f}) | 카메라 바닥 높이 {-cam[2]:.2f} m"
          + (f" | 보정 {OFS[0]:+.2f}°, {OFS[1]:+.2f}° → " if MOUNT is None else " | --mount 그대로: ") + mount_txt()
          + ("" if OFS_PAN is None else f" | pan 읽기 치우침 {panb:+.1f}° (정렬 때 {OFS_PAN:+.1f}°) 뺌"), flush=True)
    print(f"자동 시연 자세 {len(demo_ok)}/{len(DEMO)}개 (범위 안): " + " ".join(f"({p:+d},{t})" for p, t in demo_ok), flush=True)
    src = A.open_frames(a)
    # ---- cone (--cone): YOLO thread. It is the only reader of src (the page only peeks at src.frame).
    det = {"t": 0.0, "uv": None, "box": None, "pt": None, "fps": 0.0, "ready": False, "err": None, "stop": False,
           "n_hit": 0, "n_all": 0}
    dlock = threading.Lock()
    cone_on = [CONE]

    def det_loop():
        try:
            from ultralytics import YOLO
            model = YOLO(MODEL, task="detect")
            ok_, f_ = src.read(timeout=5.0)
            if ok_ and f_ is not None:
                model.predict(f_, conf=CONF, verbose=False)    # warm-up (engine load)
        except Exception as e:
            det["err"] = f"{type(e).__name__}: {e}"
            print(f"YOLO 준비 실패: {det['err']}", flush=True)
            return
        names = getattr(model, "names", None) or {}
        want_cls = [i for i, nm in dict(names).items() if "cone" in str(nm).lower()]
        det["ready"] = True
        print(f"YOLO 준비됨: {MODEL} (클래스 {dict(names)}, 라바콘 번호 {want_cls or '전부'}, conf ≥ {CONF})", flush=True)
        n, t_fps, last_uv = 0, time.time(), None
        while not det["stop"]:
            ok_, f_ = src.read(timeout=1.0)
            if not ok_ or f_ is None:
                continue
            t_arr = getattr(src, "t_arrival", None) or time.time()
            r = model.predict(f_, conf=CONF, verbose=False)[0]
            n += 1
            det["n_all"] += 1
            if time.time() - t_fps >= 2.0:
                det["fps"], n, t_fps = n / (time.time() - t_fps), 0, time.time()
            bx = r.boxes
            if bx is None or len(bx) == 0:
                continue
            xyxy = np.asarray(bx.xyxy.cpu().numpy(), float)
            cf = np.asarray(bx.conf.cpu().numpy(), float)
            if want_cls:
                keep = np.isin(np.asarray(bx.cls.cpu().numpy(), int), want_cls)
                xyxy, cf = xyxy[keep], cf[keep]
                if len(cf) == 0:
                    continue
            k = int(np.argmax(cf))
            if last_uv is not None and len(cf) > 1:            # several cones: stay on the one near the last pick
                cu, cv_ = (xyxy[:, 0] + xyxy[:, 2]) / 2, (xyxy[:, 1] + xyxy[:, 3]) / 2
                dist = np.hypot(cu - last_uv[0], cv_ - last_uv[1])
                k = int(np.argmin(np.where(cf >= 0.7 * cf.max(), dist, np.inf)))
            x1, y1, x2, y2 = (float(x) for x in xyxy[k])
            uv = ((x1 + x2) / 2, y2 if CONE_PT == "bottom" else (y1 + y2) / 2)
            pt = a8.angles_at(t_arr - LAG)
            last_uv = uv
            det["n_hit"] += 1
            with dlock:
                det.update(t=t_arr, uv=uv, box=(x1, y1, x2, y2, float(cf[k])), pt=pt)

    def cam_target(pt, uv):
        """A8 (pan, tilt) [deg, readings] that put the pixel uv (seen at attitude pt) on the image center"""
        uu, vv = _orig_und(uv[0], uv[1], K, D)
        dw = A.rs.rz(-pose[3]) @ A.rs.pixel_ray_world(uu, vv, K, pt[0] - panb, pt[1], pose[3])
        return (math.degrees(math.atan2(dw[1], dw[0])) + panb,
                math.degrees(math.atan2(dw[2], math.hypot(dw[0], dw[1]))))

    det_thread = None
    if CONE:
        det_thread = threading.Thread(target=det_loop, daemon=True)
        det_thread.start()
        print(f"라바콘 모드: YOLO {MODEL}, 영상 지연 {LAG:.2f} s, 카메라 이득 {CAM_GAIN}, 멈춤 폭 {CAM_DEAD}°, "
              f"레이저는 상자 {'아래 가운데' if CONE_PT == 'bottom' else '가운데'}", flush=True)
    status("waiting for lidar gimbal start", "라이다 짐벌 시작 기다리는 중 (약 10초)")
    g = A.start_bgc(a, att)
    state = {"cmd": None, "why": "", "ang": None}

    def send(jr, jp):
        ph, th = A.rs.horizon_angles(R_att @ A.rs.R_bl(jr, jp))
        g.command(ph, th)

    def measure_lag(pa, pb, jA, jB):
        """video lag: from the settled A/B means take the spot where A is brightest vs B (+) and where B is (-);
        command B and watch each new frame's (+ spot - - spot) slide from the A value (c = 0) to the B value (c = 1).
        Only small disks are used (a whole-window template is swamped by noise). -> seconds from the B command, or None"""
        H, W = pa[0].shape
        x0, x1 = int(max(0, u0 - WIN)), int(min(W, u0 + WIN + 1))
        y0, y1 = int(max(0, v0 - WIN)), int(min(H, v0 + WIN + 1 + 40))
        sa_ = (pa[0] + 0.3 * pa[1])[y0:y1, x0:x1].astype(np.float32)
        sb_ = (pb[0] + 0.3 * pb[1])[y0:y1, x0:x1].astype(np.float32)
        Db = A._box_blur(sa_ - sb_, 2)
        py_, px_ = np.unravel_index(int(np.argmax(Db)), Db.shape)
        ny_, nx_ = np.unravel_index(int(np.argmin(Db)), Db.shape)
        yy, xx = np.mgrid[0:Db.shape[0], 0:Db.shape[1]]
        mp = (xx - px_) ** 2 + (yy - py_) ** 2 <= 8 ** 2
        mn = (xx - nx_) ** 2 + (yy - ny_) ** 2 <= 8 ** 2

        def s_of(img):
            return float(img[mp].mean() - img[mn].mean())

        s_a, s_b = s_of(sa_), s_of(sb_)
        if s_a - s_b < 5.0:
            print(f"    영상 지연: A/B 차이가 작아 못 잼 ({s_a - s_b:.1f})", flush=True)
            return None
        status("measuring video lag", "영상 지연 재는 중 (레이저를 한 번 움직임)")
        time.sleep(max(CHECKWAIT, state.get("wait", 0.0)))   # still at A (check() ended there): picture shows A
        t0 = time.time()
        send(*jB)
        series = []
        while time.time() - t0 < 6.0:
            ok, f = src.read(timeout=1.0)
            if not ok or f is None:
                continue
            r, b = A._redness(f[y0:y1, x0:x1])
            series.append((time.time() - t0, (s_a - s_of((r + 0.3 * b).astype(np.float32))) / (s_a - s_b)))
        send(*jA)
        A.settle(g, jA)
        if len(series) < 10:
            print(f"    영상 지연: 프레임이 너무 적음 ({len(series)}개 / 6 s)", flush=True)
            return None
        early = float(np.mean([c for t, c in series[:3]]))
        late = float(np.mean([c for t, c in series[-5:]]))
        t_hit = next((t for t, c in series if c > 0.5), None)
        print(f"    영상 지연: 명령 → 화면 바뀜 {t_hit if t_hit is not None else float('nan'):.2f} s (프레임 {len(series) / 6.0:.1f}/s,"
              f" 처음 {early:+.2f} → 끝 {late:+.2f}; + 점 ({px_ + x0},{py_ + y0}) - 점 ({nx_ + x0},{ny_ + y0}))", flush=True)
        if t_hit is None or abs(early) > 0.35 or late < 0.65:
            print("    영상 지연: 결과가 깨끗하지 않아 대기는 그대로", flush=True)
            return None
        return t_hit

    def check(fix):
        """wiggle (beam WIG deg down and back) at the current camera pose -> dot error from the center;
        fix: take the laser direction from where the dot really is, re-aim, measure again (up to 3 times)"""
        import math as m_
        ok = False
        for it in range(3 if fix else 1):
            ang = a8.angles()
            if ang is None or state["cmd"] is None:
                status("check: no A8 angle / no aim", "오차 재기: A8 각도 또는 조준 없음")
                return
            jr, jp = state["cmd"]
            dpx = fy * m_.tan(m_.radians(WIG))
            jb, why_b = want(ang[0], ang[1], u0, v0 + dpx)    # B = aim WIG deg lower ON SCREEN -> dot moves straight down
            if jb is None or why_b:
                jb = (jr, jp + WIG)
            ncyc = max(CYC, 4)
            wait = state.get("wait", CHECKWAIT)
            sa, sb = [], []
            for k in range(ncyc):
                status(f"check: wiggle {k + 1}/{ncyc}", f"오차 재는 중: 레이저를 {WIG}° 위아래로 ({k + 1}/{ncyc}) - 카메라 멈춤")
                for jj, acc in (((jr, jp), sa), (tuple(jb), sb)):
                    send(*jj)
                    A.settle(g, jj)
                    time.sleep(wait)
                    mm = A.grab_mean(src, NF, 3.0)
                    if mm is None:
                        return
                    acc.append(mm)
            send(jr, jp)
            A.settle(g, (jr, jp))
            pa = (np.mean([x[0] for x in sa], 0), np.mean([x[1] for x in sa], 0))
            pb = (np.mean([x[0] for x in sb], 0), np.mean([x[1] for x in sb], 0))
            if "lag" not in state:
                state["lag"] = measure_lag(pa, pb, (jr, jp), tuple(jb))
                if state["lag"] is not None:
                    state["wait"] = max(CHECKWAIT, state["lag"] + 0.6)       # only ever longer than --check-wait
                    print(f"    이후 흔들기 대기 {state['wait']:.1f} s", flush=True)
            dot, txt = find_dot_wig(pa, pb, (u0, v0), dpx)
            _view["dot"] = None if dot is None else dot[:2]
            if dot is None:
                print(f"  오차 재기 (카메라 {ang[0]:+.1f}, {ang[1]:.1f}): 점 못 찾음, {txt}", flush=True)
                status("check: no dot", f"오차 재기: 점 못 찾음 ({txt})")
                return
            eh = m_.degrees(m_.atan((dot[0] - u0) / fx))
            ev = m_.degrees(m_.atan((dot[1] - v0) / fy))
            err = m_.hypot(eh, ev)
            print(f"  오차 재기 (카메라 {ang[0]:+.1f}, {ang[1]:.1f}): 중심에서 좌우 {eh:+.2f}° 상하 {ev:+.2f}° (거리 {err:.2f}°) {txt}",
                  flush=True)
            status("check", f"레이저 점: 화면 중심에서 좌우 {eh:+.2f}° 상하 {ev:+.2f}° (거리 {err:.2f}°)")
            if not fix or err <= 0.5:
                ok = err <= 0.5
                break
            Pd = floor_pt(ang[0], ang[1], dot[0], dot[1])         # where the beam really went
            if Pd is None:
                return
            m = A.rs.R_bl(jr, jp).T @ body_dir(Pd)
            mv[0] = m / np.linalg.norm(m)
            nj, why = want(*ang)
            if nj is not None and not why:
                state["cmd"] = nj
                send(*nj)
                A.settle(g, nj)
            print(f"    보정 갱신 → {mount_txt()}", flush=True)
        if fix:
            status("fix done", ("다시 맞춤 완료 ✔ " if ok else "다시 맞춤: 0.5° 안 못 들어옴. ") + mount_txt())

    demo, t_demo = [], 0.0
    try:
        print("\n따라가기 시작 (페이지 버튼·화살표 키로 카메라를 움직이면 레이저가 화면 중심을 따라감)", flush=True)
        t_end = time.time() + HOLD
        t_print = 0.0
        while time.time() < t_end:
            try:
                k = _cmdq.get_nowait()
            except queue.Empty:
                k = None
            if k == "done":
                print("  '끝' 받음", flush=True)
                break
            if k in ("cone_on", "cone_off"):
                if not CONE:
                    status("no cone mode", "라바콘 모드가 아님 (--cone 으로 실행)")
                    state["msg_until"] = time.time() + 4.0
                else:
                    cone_on[0], demo = (k == "cone_on"), []
                    print(f"  라바콘 따라가기 {'켬' if cone_on[0] else '끔'}", flush=True)
                k = None
            elif CONE and k in ("find", "fix"):                   # the YOLO thread owns the frames
                status("not in cone mode", "라바콘 모드에서는 오차 재기·다시 맞추기를 못 함 (--cone 없이 실행)")
                state["msg_until"] = time.time() + 4.0
                k = None
            elif CONE and cone_on[0] and k and (len(k) in (2, 3) and k[0] in "CLRUD" or k in ("home", "demo")):
                cone_on[0] = False                                # hand control: stop following the cone
                print(f"  {k} → 라바콘 따라가기 끔 (페이지 '켜기'로 다시 켬)", flush=True)
            if k and k[0] == "C" and len(k) == 3:
                step = 2.0 if k[2] == "1" else 10.0
                dp, dt = {"L": (-step, 0), "R": (step, 0), "U": (0, -step), "D": (0, step)}[k[1]]
                cam_cmd = [max(-60.0, min(60.0, cam_cmd[0] + dp)), max(10.0, min(80.0, cam_cmd[1] + dt))]
                demo = []
                a8.set_angles(*cam_cmd)
                print(f"  카메라 → pan {cam_cmd[0]:+.0f} tilt {cam_cmd[1]:.0f}", flush=True)
            elif k == "home":
                demo, cam_cmd = [], list(home)
                a8.set_angles(*cam_cmd)
            elif k == "demo":
                demo, t_demo = list(demo_ok), 0.0
                print("  자동 시연 시작", flush=True)
            elif k == "stop":
                demo = []
            elif k in ("find", "fix"):
                demo = []
                check(k == "fix")
                state["msg_until"] = time.time() + 10.0          # keep the result on the page for a while
            elif k and k[0] in "LRUD" and len(k) == 2:            # hand nudge: move the dot on screen, then take the
                demo = []                                         # laser direction as "now it is where the model says"
                s_ = 1.0 if k[1] == "2" else 0.2
                dh, dv = {"L": (-s_, 0.0), "R": (s_, 0.0), "U": (0.0, -s_), "D": (0.0, s_)}[k[0]]
                ang = a8.angles()
                if ang is not None:
                    nj, why = want(ang[0], ang[1], u0 + fx * math.tan(math.radians(dh)),
                                   v0 + fy * math.tan(math.radians(dv)))
                    if nj is not None and not why:
                        send(*nj)
                        A.settle(g, nj)
                        P_c = floor_pt(ang[0], ang[1], u0, v0)
                        if P_c is not None:
                            m = A.rs.R_bl(*nj).T @ body_dir(P_c)
                            mv[0] = m / np.linalg.norm(m)
                            state["cmd"] = nj
                        print(f"  손 조정 {k} (카메라 {ang[0]:+.1f}, {ang[1]:.1f}): 관절 롤 {nj[0]:+.2f} 피치 {nj[1]:.2f}"
                              f" → {mount_txt()}", flush=True)
                        status("nudge", f"레이저 손 조정 {k}: {mount_txt()}")
                    else:
                        status("nudge refused", f"손 조정 못 함: {why or '조준 불가'}")
                    state["msg_until"] = time.time() + 4.0
            if demo and time.time() >= t_demo:
                cam_cmd = list(demo.pop(0))
                a8.set_angles(*cam_cmd)
                t_demo = time.time() + 4.0
                print(f"  시연: 카메라 → pan {cam_cmd[0]:+.0f} tilt {cam_cmd[1]:.0f}" + ("" if demo else " (마지막)"), flush=True)
            cone_txt, cj = "", None
            if CONE:
                with dlock:
                    dd = dict(det)
                fresh = dd["uv"] is not None and dd["pt"] is not None and time.time() - dd["t"] < 0.8
                _view["box"] = dd["box"] if fresh else None
                if det["err"]:
                    cone_txt = " | ★YOLO 실패: " + det["err"][:80]
                elif not det["ready"]:
                    cone_txt = " | YOLO 준비 중"
                else:
                    cone_txt = (f" | YOLO {dd['fps']:.0f}장/s, " + (f"라바콘 {dd['box'][4]:.2f}" if fresh else "라바콘 없음")
                                + ("" if cone_on[0] else " (따라가기 꺼짐)"))
                if fresh and cone_on[0]:
                    if dd["t"] != state.get("t_used"):                 # new detection: camera toward the cone
                        state["t_used"] = dd["t"]
                        tp, tt = cam_target(dd["pt"], dd["uv"])
                        ep, et = tp - cam_cmd[0], tt - cam_cmd[1]
                        if math.hypot(ep, et) > CAM_DEAD:
                            cam_cmd = [max(-60.0, min(60.0, cam_cmd[0] + CAM_GAIN * ep)),
                                       max(10.0, min(80.0, cam_cmd[1] + CAM_GAIN * et))]
                            a8.set_angles(*cam_cmd)
                        state["cone_j"] = want(dd["pt"][0], dd["pt"][1], dd["uv"][0], dd["uv"][1])
                    cj = state.get("cone_j")
            ang = a8.angles()
            if ang is not None:
                j, why = cj if cj is not None else want(*ang)  # laser: on the cone (world point) or the image center
                state["ang"], state["why"] = ang, why
                if j is not None and not why:
                    last = state["cmd"]
                    if last is None or abs(j[0] - last[0]) > 0.15 or abs(j[1] - last[1]) > 0.15:
                        send(*j)
                        state["cmd"] = j
                        _view["dot"] = None
                if time.time() > state.get("msg_until", 0.0) or demo or (k and k[0] == "C"):
                    c = state["cmd"]
                    status(f"follow: A8 {ang[0]:+.1f} {ang[1]:.1f}" + (" (demo)" if demo else ""),
                           f"따라가는 중{' (자동 시연)' if demo else ''}: 카메라 pan {ang[0]:+.1f}° tilt {ang[1]:.1f}° → 레이저 관절 "
                           + ("-" if c is None else f"롤 {c[0]:+.1f}° 피치 {c[1]:.1f}°")
                           + (" (라바콘 조준)" if cj is not None else "") + (f" | ★{why}" if why else "") + cone_txt)
                if why and time.time() > t_print:
                    print(f"  ★ 카메라 pan {ang[0]:+.1f} tilt {ang[1]:.1f}: {why}", flush=True)
                    t_print = time.time() + 3.0
            time.sleep(0.05)
        print(f"\n끝. {mount_txt()} (m = {mv[0][0]:.5f} {mv[0][1]:+.5f} {mv[0][2]:+.5f})", flush=True)
    finally:
        _view["dot"] = None
        _view["box"] = None
        det["stop"] = True
        if det_thread is not None:
            det_thread.join(timeout=3.0)
            print(f"YOLO: 프레임 {det['n_all']}장 중 라바콘 {det['n_hit']}장", flush=True)
        status("done - laser parked straight down", "끝 - 레이저를 바로 아래로, 카메라는 처음 자세로")
        try:
            A.park(g, att)
        except Exception as e:
            print("park 실패:", e, flush=True)
        try:
            A.close_bgc(g)
        except Exception as e:
            print("BGC 닫기 실패:", e, flush=True)
        try:
            a8.set_angles(*home)
            if A8_FOLLOW:
                time.sleep(2.0)
                a8.set_mode("lock")                            # back to the mode the project code expects
        except Exception as e:
            print("A8 되돌리기 실패:", e, flush=True)
        _view["src"] = None
        src.release()
        a8.close()
    return dict(ok=True, rows=[], msgs=[])


A8_FOLLOW = "--a8-follow" in argv     # A8 in Follow mode (yaw tied to the frame). In Lock mode the A8 holds a WORLD heading
if A8_FOLLOW:                          #   that drifts: 2026-12-06 it turned by itself from -1 to -18 deg pan in ~5 min on
    argv.remove("--a8-follow")         #   the bench (the reading tracked it), so "pan 0" was a different place every run
    _orig_open_a8 = A.open_a8

    def _open_a8_follow(a):
        g = _orig_open_a8(a)                                   # lock mode + --a8 angles (aim_check as it is)
        g.set_mode("follow")
        time.sleep(0.3)
        if a.a8:
            g.set_angles(*a.a8)
            time.sleep(2.5)
        print("A8 Follow 모드 (기체 방향 기준, 방향 흐름 없음)", flush=True)
        return g

    A.open_a8 = _open_a8_follow
A.open_bgc = open_bgc
A.start_bgc = start_bgc
A.open_frames = open_frames
if FOLLOW:
    A.cmd_laser = cmd_follow
elif ALIGN:
    A.cmd_laser = cmd_align
elif not ONE_REF:
    A.cmd_laser = cmd_laser_pp
A.laser_points = laser_points
A.undistort_px = undistort_px
A.find_dot = find_dot
r = A.main(argv)
sys.exit(r if isinstance(r, int) else 0)
