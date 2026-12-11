# A8 check (runs on the Jetson, MOVES THE A8, saves no images):
#  A) reported gimbal angle vs actual camera rotation measured from the video (SIFT + calibrated K, D)
#  B) video latency: time between gimbal-reported motion and the motion seen in the video
#   python3 -u a8_angle_latency.py [lock|follow] [nolat]      (default: lock, with latency test)
import math, os, sys, threading, time
MODE = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("lock", "follow") else "lock"
DO_LAT = "nolat" not in sys.argv
sys.path.insert(0, os.path.expanduser("~/rover_tracking"))
import numpy as np
import cv2
from siyi_gimbal import SiyiGimbal

URL = "rtsp://192.168.144.25:8554/main.264"
fs = cv2.FileStorage(os.path.expanduser("~/rover_tracking/gimbal_calib.yaml"), cv2.FILE_STORAGE_READ)
K = fs.getNode("camera_matrix").mat(); D = fs.getNode("dist_coeffs").mat().reshape(-1); fs.release()
SMALL = 4                                                   # latency test works on 1/4 size frames


class Frames(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock(); self.latest = None; self.t_latest = 0.0
        self.rec = None; self.stop = False
        self.cap = cv2.VideoCapture(URL)

    def run(self):
        while not self.stop:
            ok, f = self.cap.read()
            t = time.time()
            if not ok:
                time.sleep(0.01); continue
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            with self.lock:
                self.latest, self.t_latest = g, t
                if self.rec is not None:
                    self.rec.append((t, cv2.resize(g, (g.shape[1] // SMALL, g.shape[0] // SMALL), interpolation=cv2.INTER_AREA)))

    def frame_after(self, t0, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.latest is not None and self.t_latest > t0:
                    return self.latest.copy(), self.t_latest
            time.sleep(0.01)
        return None, None


class G(SiyiGimbal):
    def __init__(self, *a, **k):
        self.log, self.logging = [], False
        super().__init__(*a, **k)

    def _store(self, pan, tilt, roll):
        super()._store(pan, tilt, roll)
        if self.logging:
            self.log.append((time.time(), pan, tilt))


g = G("192.168.144.25")
poll_stop = False


def poller():
    while not poll_stop:
        g.request_attitude(); time.sleep(0.02)


threading.Thread(target=poller, daemon=True).start()
g.set_mode(MODE)
print(f"gimbal mode: {MODE}", flush=True)
time.sleep(1.0)
fr = Frames(); fr.start()
if fr.frame_after(0, 15.0)[0] is None:
    sys.exit("no video")
print(f"video {fr.latest.shape[1]}x{fr.latest.shape[0]}, calib fx {K[0,0]:.1f}", flush=True)


def settle(min_s=1.5, max_s=5.0):
    t0 = time.time(); hist = []
    while time.time() - t0 < max_s:
        time.sleep(0.05)
        if g.pan is not None:
            hist.append((time.time(), g.pan, g.tilt))
        if time.time() - t0 > min_s:
            rec = [h for h in hist if h[0] > time.time() - 0.5]
            if rec and max(abs(h[1] - rec[0][1]) for h in rec) < 0.15 and max(abs(h[2] - rec[0][2]) for h in rec) < 0.15:
                break


def reported(sec=0.5):
    vals = []; end = time.time() + sec
    while time.time() < end:
        if g.pan is not None:
            vals.append((g.pan, g.tilt))
        time.sleep(0.02)
    a = np.array(vals)
    return float(a[:, 0].mean()), float(a[:, 1].mean())


sift = cv2.SIFT_create(4000)
bf = cv2.BFMatcher()


def bearings(p):
    n = cv2.undistortPoints(p.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)
    b = np.c_[n, np.ones(len(n))]
    return b / np.linalg.norm(b, axis=1, keepdims=True), n


def Ry(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rx(a):
    c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


REF = {}


def rotation(ref, cur):
    if "f" not in REF:
        REF["f"] = sift.detectAndCompute(ref, None)
    kr, dr = REF["f"]
    kc, dc = sift.detectAndCompute(cur, None)
    if dr is None or dc is None:
        return None
    good = [m for m, n in bf.knnMatch(dc, dr, k=2) if m.distance < 0.75 * n.distance]
    if len(good) < 30:
        return None
    pc = np.float32([kc[m.queryIdx].pt for m in good]); pr = np.float32([kr[m.trainIdx].pt for m in good])
    bc, nc = bearings(pc); br, nr = bearings(pr)
    _, mask = cv2.findHomography(nc, nr, cv2.RANSAC, 2.0 / K[0, 0])
    inl = mask.ravel().astype(bool)
    U, S, Vt = np.linalg.svd(bc[inl].T @ br[inl])
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T                    # br ~ R bc  (current camera -> reference camera)
    f = R @ np.array([0.0, 0.0, 1.0])
    pan = math.degrees(math.atan2(f[0], f[2])); tilt = math.degrees(math.atan2(f[1], math.hypot(f[0], f[2])))
    res = Ry(math.radians(pan)) @ Rx(-math.radians(tilt))
    Rr = res.T @ R
    roll = math.degrees(math.atan2(Rr[1, 0], Rr[0, 0]))
    fit = np.degrees(np.arccos(np.clip(((R @ bc[inl].T).T * br[inl]).sum(1), -1, 1)))
    return pan, tilt, roll, int(inl.sum()), float(np.median(fit))


# ================= A) angle accuracy =================
print("\n[A] reported angle vs camera rotation seen in the video (reference = front)", flush=True)
g.set_angles(0, 0); settle()
time.sleep(0.6); p0, t0_ = reported()
ref, _ = fr.frame_after(time.time())
POSES = [(10, 0), (20, 0), (-10, 0), (-20, 0), (0, 10), (0, 20), (15, 15)]
rows = []
print(f"  ref reported pan {p0:+.2f} tilt {t0_:+.2f}", flush=True)
print("   command      | reported change  | video change     | video - reported | roll  matches", flush=True)
for cp, ct in POSES:
    g.set_angles(cp, ct); settle()
    t_s = time.time() + 0.6; time.sleep(0.6)
    rp, rt = reported()
    cur, _ = fr.frame_after(t_s)
    r = rotation(ref, cur) if cur is not None else None
    dp, dt = rp - p0, rt - t0_
    if r is None:
        print(f"  ({cp:+3d},{ct:+3d})     | {dp:+7.2f} {dt:+7.2f} | (too few matches)", flush=True); continue
    vp, vt, vr, n, fit = r
    rows.append((cp, ct, dp, dt, vp, vt, vr))
    print(f"  ({cp:+3d},{ct:+3d})     | {dp:+7.2f} {dt:+7.2f} | {vp:+7.2f} {vt:+7.2f} | {vp - dp:+7.2f} {vt - dt:+7.2f} | {vr:+5.2f} {n:5d} (fit {fit:.3f} deg)", flush=True)
if rows:
    a = np.array(rows)
    ep, et = a[:, 4] - a[:, 2], a[:, 5] - a[:, 3]
    print(f"  pan  error (video - reported): mean {ep.mean():+.2f}, max |{np.abs(ep).max():.2f}| deg;"
          f"  scale video/reported {np.sum(a[:,4]*a[:,2])/max(1e-9, np.sum(a[:,2]**2)):.3f}", flush=True)
    print(f"  tilt error (video - reported): mean {et.mean():+.2f}, max |{np.abs(et).max():.2f}| deg;"
          f"  scale video/reported {np.sum(a[:,5]*a[:,3])/max(1e-9, np.sum(a[:,3]**2)):.3f}", flush=True)

# ================= B) latency =================
print("\n[B] video latency (gimbal report -> video)" + ("" if DO_LAT else ": skipped"), flush=True)
g.set_angles(0, 0); settle()
win = cv2.createHanningWindow((fr.latest.shape[1] // SMALL, fr.latest.shape[0] // SMALL), cv2.CV_64F)
fx_s = K[0, 0] / SMALL
lat = []
for target in ((15, 0, -15, 0) if DO_LAT else ()):
    g.log = []; g.logging = True
    with fr.lock:
        fr.rec = []
    time.sleep(0.6)
    g.set_angles(target, 0)
    time.sleep(2.6)
    g.logging = False
    with fr.lock:
        recs, fr.rec = fr.rec, None
    gl = np.array(g.log)
    if len(recs) < 20 or len(gl) < 20:
        print(f"  step -> {target:+d}: not enough data (frames {len(recs)}, reports {len(gl)})", flush=True); continue
    ts = np.array([r[0] for r in recs]); cum = [0.0]
    for (_, a1), (_, a2) in zip(recs, recs[1:]):
        (dx, dy), _ = cv2.phaseCorrelate(a1.astype(np.float64), a2.astype(np.float64), win)
        cum.append(cum[-1] + dx)
    vid = -np.degrees(np.arctan(np.array(cum) / fx_s))  # camera turns right -> scene moves left
    gt, gp = gl[:, 0], gl[:, 1]

    def norm(t, y, t_cmd):
        base = np.median(y[t < t_cmd]) if np.any(t < t_cmd) else y[0]
        end = np.median(y[t > t.max() - 0.4])
        return (y - base) / (end - base if abs(end - base) > 1e-6 else 1.0)

    t_cmd = ts[0] + 0.6
    vn, gn = norm(ts, vid, t_cmd), norm(gt, gp, t_cmd)
    taus = np.arange(-0.1, 0.8, 0.005)
    sse = [np.mean((vn - np.interp(ts - tau, gt, gn)) ** 2) for tau in taus]
    tau = float(taus[int(np.argmin(sse))])

    def t50(t, y):
        i = np.argmax(y >= 0.5)
        return t[i] if y[i] >= 0.5 else None

    a50, b50 = t50(ts, vn), t50(gt, gn)
    d50 = (a50 - b50) if a50 is not None and b50 is not None else float("nan")
    lat.append(tau)
    print(f"  step -> {target:+3d} deg: best-fit latency {tau * 1000:5.0f} ms (50% crossing {d50 * 1000:5.0f} ms), "
          f"frames {len(recs)} ({len(recs) / (ts[-1] - ts[0]):.0f} fps), video step {vid[-1] - vid[0]:+.1f} deg", flush=True)
if lat:
    print(f"  => latency mean {np.mean(lat) * 1000:.0f} ms, spread {np.ptp(lat) * 1000:.0f} ms  (flight code default 200 ms)", flush=True)

g.set_mode("lock"); time.sleep(0.5)                       # leave it as the flight code expects
g.set_angles(0, 0); settle()
poll_stop = True; fr.stop = True
time.sleep(0.2); fr.cap.release(); g.close()
print("\nA8 back to front. Nothing was saved.", flush=True)
