# A8 live view with YOLO cone boxes (runs on the Jetson, does NOT move the A8 or the lidar gimbal, saves nothing).
# Serves MJPEG on 127.0.0.1:18090 on the Jetson; on the laptop:  ssh -L 18090:127.0.0.1:18090 <jetson>
# then open http://localhost:18090/ .  Stops by itself after the time given (default 600 s) or on Ctrl+C.
# Run from ~/rover_tracking (model path is relative):
#   python3 -u /tmp/cone_peek.py [seconds] [--model models/cone_detector_v3_roverneg.engine] [--conf 0.4]
import sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import numpy as np

URL = "rtsp://192.168.144.25:8554/main.264"
PORT = 18090
args = sys.argv[1:]


def opt(name, default):
    if name in args:
        i = args.index(name)
        v = args[i + 1]
        del args[i:i + 2]
        return v
    return default


MODEL = opt("--model", "models/cone_detector_v3_roverneg.engine")
CONF = float(opt("--conf", "0.4"))
lock = threading.Lock()
st = {"frame": None, "t": 0.0, "boxes": [], "fps": 0.0, "running": True, "ready": False, "err": None,
      "n_all": 0, "n_hit": 0, "best": 0.0}


def reader():
    while st["running"]:
        cap = cv2.VideoCapture(URL); fails = 0
        while st["running"] and cap.isOpened():
            ok, f = cap.read()
            if not ok:
                fails += 1
                if fails > 40:
                    break
                time.sleep(0.05); continue
            fails = 0
            with lock:
                st["frame"], st["t"] = f, time.time()
        cap.release()
        if st["running"]:
            time.sleep(1)


def detector():
    try:
        from ultralytics import YOLO
        model = YOLO(MODEL, task="detect")
    except Exception as e:
        st["err"] = f"{type(e).__name__}: {e}"
        print("YOLO 준비 실패:", st["err"], flush=True)
        return
    names = dict(getattr(model, "names", None) or {})
    want = [i for i, n in names.items() if "cone" in str(n).lower()]
    last_t, n, t_fps, first = 0.0, 0, time.time(), True
    while st["running"]:
        with lock:
            f, t = st["frame"], st["t"]
        if f is None or t == last_t:
            time.sleep(0.005); continue
        last_t = t
        r = model.predict(f, conf=CONF, verbose=False)[0]
        if first:
            first = False
            st["ready"] = True
            print(f"YOLO 준비됨: {MODEL} 클래스 {names} (라바콘 번호 {want or '전부'}), conf ≥ {CONF}", flush=True)
        n += 1
        st["n_all"] += 1
        if time.time() - t_fps >= 2.0:
            st["fps"], n, t_fps = n / (time.time() - t_fps), 0, time.time()
        out = []
        if r.boxes is not None and len(r.boxes):
            xyxy = r.boxes.xyxy.cpu().numpy()
            cf = r.boxes.conf.cpu().numpy()
            cl = r.boxes.cls.cpu().numpy().astype(int)
            out = [(*map(float, xyxy[k]), float(cf[k]), int(cl[k])) for k in range(len(cf)) if not want or cl[k] in want]
        if out:
            st["n_hit"] += 1
            st["best"] = max(st["best"], max(b[4] for b in out))
        with lock:
            st["boxes"] = out


def jpeg():
    with lock:
        f, boxes = st["frame"], list(st["boxes"])
    if f is None:
        v = np.zeros((540, 960, 3), np.uint8)
        cv2.putText(v, "waiting for video...", (30, 270), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
        sx = sy = 0.5
    else:
        sx, sy = 960 / f.shape[1], 540 / f.shape[0]
        v = cv2.resize(f, (960, 540))
        cv2.drawMarker(v, (480, 270), (255, 255, 255), cv2.MARKER_CROSS, 40, 2)
    for (x1, y1, x2, y2, c, k) in boxes:
        cv2.rectangle(v, (int(x1 * sx), int(y1 * sy)), (int(x2 * sx), int(y2 * sy)), (0, 140, 255), 3)
        cv2.putText(v, f"{c:.2f}", (int(x1 * sx), max(60, int(y1 * sy) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 140, 255), 2)
    cv2.rectangle(v, (0, 0), (960, 44), (0, 0, 0), -1)
    txt = (f"YOLO error: {st['err'][:60]}" if st["err"] else "YOLO loading..." if not st["ready"] else
           f"YOLO {st['fps']:.0f}/s   cones {len(boxes)}" + (f"   best {max(b[4] for b in boxes):.2f}" if boxes else ""))
    cv2.putText(v, txt, (10, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
    return cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()


PAGE = """<html><head><meta charset="utf-8"><title>A8 cone peek</title></head>
<body style="margin:0;background:#111;color:#eee;font-family:sans-serif">
<div style="padding:6px">A8 화면 + YOLO 라바콘 상자 (모터 안 움직임, 저장 안 함). 주황 네모 = 찾은 라바콘, 숫자 = 확신도</div>
<img src="/stream" style="display:block;width:100%;max-height:92vh;object-fit:contain"></body></html>""".encode("utf-8")


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=fr")
            self.send_header("Cache-Control", "no-store"); self.end_headers()
            try:
                while st["running"]:
                    j = jpeg()
                    self.wfile.write(b"--fr\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.end_headers()
            self.wfile.write(PAGE)


def main():
    secs = float(args[0]) if args else 600.0
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H); srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=detector, daemon=True).start()
    print(f"cone peek on 127.0.0.1:{PORT} for {secs:.0f} s (motors not moved, nothing saved)", flush=True)
    t0 = time.time()
    try:
        while time.time() - t0 < secs:
            time.sleep(3.0)
            if st["ready"]:
                with lock:
                    b = list(st["boxes"])
                print(f"{time.time() - t0:5.0f} s  YOLO {st['fps']:.0f}/s  지금 라바콘 {len(b)}개"
                      + (f" (확신도 {max(x[4] for x in b):.2f}, 중심 {(b[0][0] + b[0][2]) / 2:.0f},{(b[0][1] + b[0][3]) / 2:.0f})" if b else "")
                      + f"  누적 {st['n_hit']}/{st['n_all']}장", flush=True)
    except KeyboardInterrupt:
        pass
    st["running"] = False; srv.shutdown()
    print(f"끝: 라바콘 찾은 프레임 {st['n_hit']}/{st['n_all']}, 최고 확신도 {st['best']:.2f}", flush=True)


main()
