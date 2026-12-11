# A8 live view with a texture score (runs on the Jetson, does NOT move the A8, saves nothing).
# Serves MJPEG on 127.0.0.1:18090 on the Jetson; on the laptop:  ssh -L 18090:127.0.0.1:18090 <jetson>
# then open http://localhost:18090/ .  Stops by itself after the time given (default 900 s) or on Ctrl+C.
#   python3 -u a8_live_view.py [seconds]
import sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import numpy as np

URL = "rtsp://192.168.144.25:8554/main.264"
PORT = 18090
GOOD, OK = 1500, 500                                        # SIFT features in the full frame (a8_wide_angle needs >= 500)
lock = threading.Lock()
st = {"frame": None, "feat": None, "sharp": None, "running": True}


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
                st["frame"] = f
        cap.release()
        if st["running"]:
            time.sleep(1)


def scorer():
    sift = cv2.SIFT_create(4000)
    while st["running"]:
        with lock:
            f = st["frame"]
        if f is not None:
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            n = len(sift.detect(g, None)); s = cv2.Laplacian(g, cv2.CV_64F).var()
            with lock:
                st["feat"], st["sharp"] = n, s
        time.sleep(0.7)


def jpeg():
    with lock:
        f, n, s = st["frame"], st["feat"], st["sharp"]
    if f is None:
        v = np.zeros((540, 960, 3), np.uint8)
        cv2.putText(v, "waiting for video...", (30, 270), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
    else:
        v = cv2.resize(f, (960, 540))
    cv2.rectangle(v, (0, 0), (960, 44), (0, 0, 0), -1)
    if n is not None:
        txt, col = (("GOOD", (0, 255, 0)) if n >= GOOD else ("OK", (0, 255, 255)) if n >= OK else ("TOO PLAIN", (0, 0, 255)))
        cv2.putText(v, f"{txt}   features {n}   sharpness {s:.0f}", (10, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
    return cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()


PAGE = b"""<html><head><title>A8 live</title></head><body style="margin:0;background:#111;color:#eee;font-family:sans-serif">
<div style="padding:6px">A8 live view (saves nothing). Aim for GOOD: things with edges and patterns, 1 m or more away.</div>
<img src="/stream" style="display:block;width:100%;max-height:92vh;object-fit:contain"></body></html>"""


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
            self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers()
            self.wfile.write(PAGE)


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H); srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=scorer, daemon=True).start()
    print(f"live view on 127.0.0.1:{PORT} for {secs:.0f} s (nothing is saved)", flush=True)
    t0 = time.time(); last = None
    try:
        while time.time() - t0 < secs:
            time.sleep(1.0)
            with lock:
                n = st["feat"]
            if n is not None and n != last:
                print(f"features {n}", flush=True); last = n
    except KeyboardInterrupt:
        pass
    st["running"] = False; srv.shutdown()
    print("live view stopped", flush=True)


main()
