# A8 wide-angle check (runs on the Jetson, MOVES THE A8 to pan +-120 and tilt 60 down, saves no images).
# Compares the angle the A8 reports with the real camera rotation measured from the video (SIFT + calibrated K, D).
# Past the field of view a view can no longer be compared with the front view, so the rotation is chained:
# every pose is compared with the previous one (15 deg apart) and the rotations are multiplied.
#   python3 -u a8_wide_angle.py
import math, os, sys, threading, time
import numpy as np
import cv2

URL = "rtsp://192.168.144.25:8554/main.264"
CALIB = os.path.expanduser("~/rover_tracking/gimbal_calib.yaml")
K = D = None                                                # set in main() (or by the offline test)
SETTLE_MIN, SETTLE_MAX, WAIT_FRAME, REPORT_S = 1.5, 8.0, 0.6, 0.5
PAN_STEPS = (5, 10, 15, 20, 30, 45, 60, 75, 90, 105, 120)  # flight code searches pan -120..+120; error changes fast near front
TILT_STEPS = (15, 30, 45, 60)                               # flight code searches tilt 15 / 45
MIN_REF_FEATURES = 500                                      # good runs had 2500-3100 at the front; a plain wall gave ~20

sift = cv2.SIFT_create(4000)
bf = cv2.BFMatcher()


def Ry(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rx(a):
    c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def bearings(p):
    n = cv2.undistortPoints(p.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)
    b = np.c_[n, np.ones(len(n))]
    return b / np.linalg.norm(b, axis=1, keepdims=True), n


def feats(img):
    return sift.detectAndCompute(img, None)


def rel_rot(fa, fb):
    """(R, inliers, median fit deg) with  bearing_a ~ R @ bearing_b  (camera b -> camera a), or None"""
    (ka, da), (kb, db) = fa, fb
    if da is None or db is None or len(ka) < 30 or len(kb) < 30:
        return None
    good = [p[0] for p in bf.knnMatch(db, da, k=2) if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
    if len(good) < 30:
        return None
    pb = np.float32([kb[m.queryIdx].pt for m in good]); pa = np.float32([ka[m.trainIdx].pt for m in good])
    bb, nb = bearings(pb); ba, na = bearings(pa)
    _, mask = cv2.findHomography(nb, na, cv2.RANSAC, 2.0 / K[0, 0])
    if mask is None:
        return None
    inl = mask.ravel().astype(bool)
    if inl.sum() < 20:
        return None
    U, _, Vt = np.linalg.svd(bb[inl].T @ ba[inl])
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    fit = np.degrees(np.arccos(np.clip(((R @ bb[inl].T).T * ba[inl]).sum(1), -1, 1)))
    return R, int(inl.sum()), float(np.median(fit))


def pan_tilt_roll(R):
    """camera -> front camera rotation -> (pan right +, tilt down +, roll) [deg]"""
    f = R @ np.array([0.0, 0.0, 1.0])
    pan = math.degrees(math.atan2(f[0], f[2])); tilt = math.degrees(math.atan2(f[1], math.hypot(f[0], f[2])))
    Rr = (Ry(math.radians(pan)) @ Rx(-math.radians(tilt))).T @ R
    return pan, tilt, math.degrees(math.atan2(Rr[1, 0], Rr[0, 0]))


def settle(g):
    t0 = time.time(); hist = []
    while time.time() - t0 < SETTLE_MAX:
        time.sleep(0.05)
        if g.pan is not None:
            hist.append((time.time(), g.pan, g.tilt))
        if time.time() - t0 > SETTLE_MIN:
            rec = [h for h in hist if h[0] > time.time() - 0.5]
            if rec and max(abs(h[1] - rec[0][1]) for h in rec) < 0.15 and max(abs(h[2] - rec[0][2]) for h in rec) < 0.15:
                return


def grab(g, fr):
    """(pan, tilt, frame taken after the gimbal settled, raw A8 pan). pan is corrected if siyi_gimbal has the table"""
    t_s = time.time() + WAIT_FRAME; time.sleep(WAIT_FRAME)
    vals = []; end = time.time() + REPORT_S
    while time.time() < end:
        if g.pan is not None:
            raw = getattr(g, "pan_raw", None)
            vals.append((g.pan, g.tilt, g.pan if raw is None else raw))
        time.sleep(0.02)
    a = np.array(vals)
    img, _ = fr.frame_after(t_s)
    return float(a[:, 0].mean()), float(a[:, 1].mean()), img, float(a[:, 2].mean())


def chain(g, fr, name, axis, poses, ref, p0, t0, r0):
    print(f"\n[{name}] chained from the front view", flush=True)
    print("   command   | reported chg  | video chg     | video - rep   | this step: rep -> video (ratio) | roll  inl   fit  | direct"
          "         | video - raw A8 pan", flush=True)
    prev_f, prev_R, prev_v, prev_r = ref, np.eye(3), (0.0, 0.0), (0.0, 0.0)
    rows = []
    fails = 0
    for cp, ct in poses:
        g.set_angles(cp, ct); settle(g)
        rp, rt, img, rr = grab(g, fr)
        dr = (rp - p0, rt - t0)
        if img is None:
            print(f"  ({cp:+4d},{ct:+3d}) | no video frame -> chain stops", flush=True); break
        cur = feats(img)
        r = rel_rot(prev_f, cur)
        if r is None:                                   # skip this pose, compare the next one with the last good view
            fails += 1
            print(f"  ({cp:+4d},{ct:+3d}) | {dr[0]:+7.2f} {dr[1]:+6.2f} | too few matches with the last good view -> "
                  + ("chain stops" if fails >= 2 else "skipped"), flush=True)
            if fails >= 2:
                break
            continue
        fails = 0
        Rrel, n, fit = r
        R = prev_R @ Rrel
        vp, vt, vroll = pan_tilt_roll(R)
        dv = (vp, vt)
        d = rel_rot(ref, cur)
        dtxt = "      -"
        if d is not None and d[1] >= 50:
            dp_, dt_, _ = pan_tilt_roll(d[0]); dtxt = f"{dp_:+7.2f} {dt_:+6.2f}"
        sr, sv = dr[axis] - prev_r[axis], dv[axis] - prev_v[axis]
        ratio = sv / sr if abs(sr) > 1.0 else float("nan")
        print(f"  ({cp:+4d},{ct:+3d}) | {dr[0]:+7.2f} {dr[1]:+6.2f} | {vp:+7.2f} {vt:+6.2f} | {vp - dr[0]:+6.2f} {vt - dr[1]:+6.2f} |"
              f" {sr:+7.2f} -> {sv:+7.2f} ({ratio:.3f})        | {vroll:+5.2f} {n:4d} {fit:.3f} | {dtxt} | {vp - (rr - r0):+6.2f}", flush=True)
        rows.append(dict(cmd=(cp, ct)[axis], rep=dr[axis], vid=dv[axis], cross=dv[1 - axis] - dr[1 - axis], roll=vroll, ratio=ratio,
                         raw_err=vp - (rr - r0)))
        prev_f, prev_R, prev_v, prev_r = cur, R, dv, dr
    return rows


def home(g, fr, ref, p0, t0, r0):
    g.set_angles(0, 0); settle(g)
    rp, rt, img, rr = grab(g, fr)
    d = rel_rot(ref, feats(img)) if img is not None else None
    if d is None:
        print("  back at front: no match with the first front view", flush=True); return
    vp, vt, _ = pan_tilt_roll(d[0])
    print(f"  back at front: reported chg {rp - p0:+.2f} {rt - t0:+.2f} | video chg {vp:+.2f} {vt:+.2f} | "
          f"video - rep {vp - (rp - p0):+.2f} {vt - (rt - t0):+.2f} | video - raw A8 pan {vp - (rr - r0):+.2f}", flush=True)


def fit_scale(rep, vid):
    rep, vid = np.asarray(rep, float), np.asarray(vid, float)
    s = float(np.sum(rep * vid) / max(1e-9, np.sum(rep ** 2)))
    return s, float(np.abs(vid - s * rep).max())


def summary(res):
    print("\n[summary] scale = video / reported (1.000 = A8 reports correctly)", flush=True)
    for name, rows in res.items():
        if not rows:
            print(f"  {name:9s}: no data", flush=True); continue
        rep = [r["rep"] for r in rows]; vid = [r["vid"] for r in rows]; cmd = [r["cmd"] for r in rows]
        s, resid = fit_scale(rep, vid); sc, _ = fit_scale(cmd, vid)
        err = np.abs(np.array(vid) - np.array(rep)).max()
        print(f"  {name:9s}: up to {max(abs(c) for c in cmd):3.0f} deg | scale {s:.3f} | error as is max {err:5.2f} deg"
              f" -> after x{s:.3f} max {resid:.2f} deg | video/command {sc:.3f} | other axis max {max(abs(r['cross']) for r in rows):.2f},"
              f" roll max {max(abs(r['roll']) for r in rows):.2f}", flush=True)
        ratios = " ".join("%.3f" % r["ratio"] for r in rows)
        print(f"             step ratios: {ratios}", flush=True)
        if name.startswith("pan"):
            raw = np.array([r["raw_err"] for r in rows]); ev = np.array(vid) - np.array(rep)
            print(f"             pan error, video - pan used by the code: max {np.abs(ev).max():.2f}, rms {np.sqrt(np.mean(ev ** 2)):.2f}"
                  f"   | video - raw A8 pan: max {np.abs(raw).max():.2f}, rms {np.sqrt(np.mean(raw ** 2)):.2f}", flush=True)
    pan = res.get("pan right", []) + res.get("pan left", [])
    if pan:
        rep = [r["rep"] for r in pan]; vid = [r["vid"] for r in pan]
        s, resid = fit_scale(rep, vid)
        A = np.c_[rep, np.ones(len(rep))]; (s2, c2), *_ = np.linalg.lstsq(A, np.array(vid), rcond=None)
        resid2 = float(np.abs(np.array(vid) - (s2 * np.array(rep) + c2)).max())
        print(f"  pan both sides: scale {s:.3f} -> max error after scaling {resid:.2f} deg"
              f" (with offset: scale {s2:.3f}, offset {c2:+.2f}, max {resid2:.2f} deg)", flush=True)


def run(g, fr):
    g.set_mode("lock"); time.sleep(1.0)
    print(f"video {fr.latest.shape[1]}x{fr.latest.shape[0]}, calib fx {K[0, 0]:.1f}", flush=True)
    g.set_angles(0, 0); settle(g)
    p0, t0, img, r0 = grab(g, fr)
    if img is None:
        print("no video", flush=True); return
    ref = feats(img)
    corr = "ON" if getattr(sys.modules.get(type(g).__module__), "PAN_CORR_ON", False) else "off / not present"
    print(f"front: reported pan {p0:+.2f} (raw A8 {r0:+.2f}) tilt {t0:+.2f}, {len(ref[0])} features | pan correction table {corr}", flush=True)
    if len(ref[0]) < MIN_REF_FEATURES:
        print(f"front view too plain ({len(ref[0])} < {MIN_REF_FEATURES} features): turn the drone so the A8 faces a textured scene. "
              "Stopped without moving through the poses.", flush=True)
        return
    res = {}
    for name, axis, poses in (("pan right", 0, [(p, 0) for p in PAN_STEPS]),
                              ("pan left", 0, [(-p, 0) for p in PAN_STEPS]),
                              ("tilt down", 1, [(0, t) for t in TILT_STEPS])):
        res[name] = chain(g, fr, name, axis, poses, ref, p0, t0, r0)
        home(g, fr, ref, p0, t0, r0)
    summary(res)


class Frames(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock(); self.latest = None; self.t_latest = 0.0; self.stop = False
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

    def frame_after(self, t0, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.latest is not None and self.t_latest > t0:
                    return self.latest.copy(), self.t_latest
            time.sleep(0.01)
        return None, None


def main():
    global K, D
    sys.path.insert(0, os.path.expanduser("~/rover_tracking"))
    from siyi_gimbal import SiyiGimbal
    fs = cv2.FileStorage(CALIB, cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat(); D = fs.getNode("dist_coeffs").mat().reshape(-1); fs.release()
    g = SiyiGimbal("192.168.144.25")
    stop = [False]

    def poller():
        while not stop[0]:
            g.request_attitude(); time.sleep(0.02)

    threading.Thread(target=poller, daemon=True).start()
    fr = Frames(); fr.start()
    try:
        if fr.frame_after(0, 15.0)[0] is None:
            print("no video", flush=True)
        else:
            run(g, fr)
    finally:
        g.set_mode("lock"); time.sleep(0.5)                 # leave it as the flight code expects
        g.set_angles(0, 0); settle(g)
        stop[0] = True; fr.stop = True
        time.sleep(0.2); fr.cap.release(); g.close()
        print("\nA8 back to front (lock mode). Nothing was saved.", flush=True)


if __name__ == "__main__":
    main()
