"""
lidar_hw 수정안 파서 시험 (장비 없이) — 2026-12-06
  python parser_test.py
수정안(proposed/lidar_hw.py)의 BGC·TF03 프레임 해석을 가짜 바이트로 확인하고, 원본과 다른 점을 보여준다.
"""
import importlib.util
import os
import struct
import sys
import threading
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "ref"))                  # roi_scan


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


new = load(os.path.join(WS, "proposed", "lidar_hw.py"), "lidar_hw_new")
old = load(os.path.join(WS, "lidar_jetson1_v2", "jetson", "lidar_hw.py"), "lidar_hw_old")

fails = 0


def check(name, cond, detail=""):
    global fails
    fails += 0 if cond else 1
    print(f"{'OK ' if cond else 'BAD'} {name} {detail}")


def rt_frame(roll_deg, pitch_deg, n=49):
    data = bytearray(n)
    data[0] = 0x3E                                              # 데이터 안에 '>' 가 있어도 괜찮은지
    if n >= 44:
        struct.pack_into("<3h", data, 38, round(roll_deg / new.ANGLE_UNIT), round(pitch_deg / new.ANGLE_UNIT), 0)
    return new.bgc_frame(new.CMD_REALTIME_DATA, bytes(data))


def bgc():
    g = new.BgcLidarGimbal.__new__(new.BgcLidarGimbal)
    g.lock, g.h, g.n_bad_len = threading.Lock(), None, 0
    return g


# ---- BGC ----
g = bgc()
check("BGC: '>' 없는 쓰레기는 버림", g._parse(b"\x01\x02" * 500) == b"")
g = bgc()
rest = g._parse(b"\x00\x11" + rt_frame(10.0, -30.0))
check("BGC: 49 바이트 프레임 해석", g.h is not None and abs(g.h[0] - new.ROLL_SIGN * 10.0) < 0.03 and abs(g.h[1] - new.PITCH_SIGN * -30.0) < 0.03,
      f"h={None if g.h is None else (round(g.h[0], 2), round(g.h[1], 2))}")
check("BGC: 남은 버퍼 없음", rest == b"")
g = bgc()
f = rt_frame(5.0, -10.0)
r1 = g._parse(f[:20])
check("BGC: 반쪽 프레임은 기다림", g.h is None and r1 == f[:20])
g._parse(r1 + f[20:])
check("BGC: 나머지가 오면 해석", g.h is not None)
g = bgc()
g._parse(rt_frame(5.0, -10.0, n=63))
check("BGC: 길이가 49 가 아니면 안 씀 (배치가 다름)", g.h is None and g.n_bad_len == 1)
bad = bytearray(rt_frame(5.0, -10.0)); bad[-1] ^= 0xFF
g = bgc()
g._parse(bytes(bad) + rt_frame(1.0, -2.0))
check("BGC: 체크섬 틀린 프레임 뒤 정상 프레임", g.h is not None and abs(abs(g.h[0]) - 1.0) < 0.03)


# ---- TF03 ----
def tf_frame(cm, strength=500):
    f = bytearray(b"\x59\x59" + struct.pack("<HH", cm, strength) + b"\x00\x00")
    return bytes(f + bytes([sum(f) & 0xFF]))


def tf(mod):
    t = mod.TF03Serial.__new__(mod.TF03Serial)
    t.r_max, t.min_strength, t.q, t.lock = 180.0, 40, deque(maxlen=100), threading.Lock()
    return t


def old_parse(t, buf):
    """원본 _read 의 내부 반복을 그대로 (비교용)"""
    while len(buf) >= 9:
        i = buf.find(b"\x59\x59")
        if i < 0:
            buf = buf[-1:]; break
        if len(buf) < i + 9:
            buf = buf[i:]; break
        f, buf = buf[i:i + 9], buf[i + 9:]
        if sum(f[:8]) & 0xFF != f[8]:
            continue
        dist_cm, strength = struct.unpack_from("<HH", f, 2)
        t.q.append((0.0, dist_cm / 100.0))
    return buf


stream = b"\x59\x59" + tf_frame(1234) + tf_frame(1250)            # 끊긴 헤더 바로 뒤에 정상 프레임 2개
t = tf(new)
t._parse(stream)
check("TF03 수정안: 끊긴 헤더 뒤 정상 프레임 2개 다 받음", [r for _, r in t.q] == [12.34, 12.5], str([r for _, r in t.q]))
t = tf(old)
old_parse(t, stream)
print(f"    (원본은 {len(t.q)}개만 받음: {[r for _, r in t.q]})")
t = tf(new)
t._parse(tf_frame(5, strength=10) + tf_frame(300))
check("TF03 수정안: 약한 신호는 None, 정상은 거리", [r for _, r in t.q] == [None, 3.0], str([r for _, r in t.q]))

print(f"\n{'전부 OK' if fails == 0 else f'{fails}개 BAD'}")
sys.exit(1 if fails else 0)
