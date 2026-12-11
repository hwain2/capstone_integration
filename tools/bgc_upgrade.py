# Lidar gimbal BGC (8-bit, BGC3.0) helper for the 2.2b2 -> 2.40b8 upgrade (2026-12-07). Runs on the laptop or Jetson.
#   python bgc_upgrade.py COM7 info            board info + realtime angles (2.4 layout)            no motor command
#   python bgc_upgrade.py COM7 params          read profile 0, decode with the 2.4 layout           no motor command
#   python bgc_upgrade.py COM7 restore         show what 'restore --write' would change             no motor command
#   python bgc_upgrade.py COM7 restore --write write the 2.2b2 values (below) into profile 0, read back
#   python bgc_upgrade.py COM7 calib-acc       CMD_CALIB_ACC (gimbal platform level and still)
#   python bgc_upgrade.py COM7 calib-gyro      CMD_CALIB_GYRO (keep still)
#   python bgc_upgrade.py COM7 step [deg]      ★ one CMD_CONTROL pitch step, readback logged, then released
# Layout source: SimpleBGC 2.4 serial protocol spec (CMD_READ_PARAMS for board ver < 3.x, CMD_REALTIME_DATA).
import struct, sys, time
import serial

ANGLE_UNIT, SPEED_UNIT = 0.02197265625, 0.1220740379
CMD = dict(READ_PARAMS=82, WRITE_PARAMS=87, REALTIME_DATA=68, BOARD_INFO=86, CALIB_ACC=65, CALIB_GYRO=103,
           CONTROL=67, MOTORS_ON=77, ERROR=255)

L24 = [("PROFILE_ID", "B")]
for ax in ("ROLL", "PITCH", "YAW"):
    L24 += [(f"P_{ax}", "B"), (f"I_{ax}", "B"), (f"D_{ax}", "B"), (f"POWER_{ax}", "B"), (f"INVERT_{ax}", "B"), (f"POLES_{ax}", "B")]
L24 += [("ACC_LIMITER", "B"), ("EXT_FC_GAIN_ROLL", "b"), ("EXT_FC_GAIN_PITCH", "b")]
for ax in ("ROLL", "PITCH", "YAW"):
    L24 += [(f"RC_MIN_ANGLE_{ax}", "h"), (f"RC_MAX_ANGLE_{ax}", "h"), (f"RC_MODE_{ax}", "B"), (f"RC_LPF_{ax}", "B"),
            (f"RC_SPEED_{ax}", "B"), (f"RC_FOLLOW_{ax}", "b")]
L24 += [("GYRO_TRUST", "B"), ("USE_MODEL", "B"), ("PWM_FREQ", "B"), ("SERIAL_SPEED", "B"),
        ("RC_TRIM_ROLL", "b"), ("RC_TRIM_PITCH", "b"), ("RC_TRIM_YAW", "b"), ("RC_DEADBAND", "B"), ("RC_EXPO_RATE", "B"),
        ("RC_VIRT_MODE", "B"), ("RC_MAP_ROLL", "B"), ("RC_MAP_PITCH", "B"), ("RC_MAP_YAW", "B"), ("RC_MAP_CMD", "B"),
        ("RC_MAP_FC_ROLL", "B"), ("RC_MAP_FC_PITCH", "B"), ("RC_MIX_FC_ROLL", "B"), ("RC_MIX_FC_PITCH", "B"),
        ("FOLLOW_MODE", "B"), ("FOLLOW_DEADBAND", "B"), ("FOLLOW_EXPO_RATE", "B"),
        ("FOLLOW_OFFSET_ROLL", "b"), ("FOLLOW_OFFSET_PITCH", "b"), ("FOLLOW_OFFSET_YAW", "b"),
        ("AXIS_TOP", "b"), ("AXIS_RIGHT", "b"), ("GYRO_LPF", "B"), ("GYRO_SENS", "B"), ("I2C_INTERNAL_PULLUPS", "B"),
        ("SKIP_GYRO_CALIB", "B"), ("RC_CMD_LOW", "B"), ("RC_CMD_MID", "B"), ("RC_CMD_HIGH", "B"),
        ("MENU_CMD_1", "B"), ("MENU_CMD_2", "B"), ("MENU_CMD_3", "B"), ("MENU_CMD_4", "B"), ("MENU_CMD_5", "B"),
        ("MENU_CMD_LONG", "B"), ("OUTPUT_ROLL", "B"), ("OUTPUT_PITCH", "B"), ("OUTPUT_YAW", "B"),
        ("BAT_THRESHOLD_ALARM", "h"), ("BAT_THRESHOLD_MOTORS", "h"), ("BAT_COMP_REF", "h"), ("BEEPER_MODES", "B"),
        ("FOLLOW_ROLL_MIX_START", "B"), ("FOLLOW_ROLL_MIX_RANGE", "B"),
        ("BOOSTER_POWER_ROLL", "B"), ("BOOSTER_POWER_PITCH", "B"), ("BOOSTER_POWER_YAW", "B"),
        ("FOLLOW_SPEED_ROLL", "B"), ("FOLLOW_SPEED_PITCH", "B"), ("FOLLOW_SPEED_YAW", "B"),
        ("FRAME_ANGLE_FROM_MOTORS", "B"), ("CUR_PROFILE_ID", "B")]
FMT24 = "<" + "".join(f for _, f in L24)            # 105 bytes

# Profile 0 of the board on 2.2b2, read 2026-12-07 (tools/bgc_params_fw2.2b2_2026-12-07.txt), decoded against the
# 2.3 spec layout. Only fields whose position was unambiguous are restored; everything else keeps the 2.40 default.
OLD22 = dict(P_ROLL=10, I_ROLL=15, D_ROLL=12, POWER_ROLL=120, INVERT_ROLL=0, POLES_ROLL=14,
             P_PITCH=10, I_PITCH=25, D_PITCH=15, POWER_PITCH=80, INVERT_PITCH=1, POLES_PITCH=14,
             P_YAW=10, I_YAW=10, D_YAW=5, POWER_YAW=50, INVERT_YAW=0, POLES_YAW=14,
             EXT_FC_GAIN_ROLL=0, EXT_FC_GAIN_PITCH=0,
             RC_MIN_ANGLE_ROLL=-45, RC_MAX_ANGLE_ROLL=45, RC_MODE_ROLL=0, RC_LPF_ROLL=3, RC_SPEED_ROLL=10, RC_FOLLOW_ROLL=0,
             RC_MIN_ANGLE_PITCH=-90, RC_MAX_ANGLE_PITCH=90, RC_MODE_PITCH=0, RC_LPF_PITCH=3, RC_SPEED_PITCH=10, RC_FOLLOW_PITCH=0,
             RC_MIN_ANGLE_YAW=-45, RC_MAX_ANGLE_YAW=45, RC_MODE_YAW=0, RC_LPF_YAW=3, RC_SPEED_YAW=10, RC_FOLLOW_YAW=0,
             GYRO_TRUST=100, USE_MODEL=1, PWM_FREQ=1, SERIAL_SPEED=0, RC_TRIM_ROLL=0, RC_TRIM_PITCH=0, RC_TRIM_YAW=0,
             RC_DEADBAND=15, RC_EXPO_RATE=0, RC_VIRT_MODE=0, RC_MAP_ROLL=1, RC_MAP_PITCH=2, RC_MAP_YAW=0, RC_MAP_CMD=0,
             FOLLOW_MODE=0, AXIS_TOP=-3, AXIS_RIGHT=1, GYRO_LPF=0, I2C_INTERNAL_PULLUPS=1,
             OUTPUT_ROLL=1, OUTPUT_PITCH=2, OUTPUT_YAW=0)


def frame(cmd, data=b""):
    return bytes([0x3E, cmd, len(data), (cmd + len(data)) & 0xFF]) + data + bytes([sum(data) & 0xFF])


class Bgc:
    def __init__(self, port):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.02
        self.s.dtr = False; self.s.rts = False
        self.s.open()
        time.sleep(3.0)                              # the board restarts when the port opens
        self.s.reset_input_buffer(); self.buf = b""

    def frames(self, t):
        out, t_end = [], time.time() + t
        while time.time() < t_end:
            self.buf += self.s.read(self.s.in_waiting or 1)
            while True:
                i = self.buf.find(b">")
                if i < 0:
                    self.buf = b""; break
                if len(self.buf) < i + 4:
                    self.buf = self.buf[i:]; break
                c, n = self.buf[i + 1], self.buf[i + 2]
                if (c + n) & 0xFF != self.buf[i + 3]:
                    self.buf = self.buf[i + 1:]; continue
                if len(self.buf) < i + 5 + n:
                    self.buf = self.buf[i:]; break
                d = self.buf[i + 4:i + 4 + n]; ok = (sum(d) & 0xFF) == self.buf[i + 4 + n]
                self.buf = self.buf[i + 5 + n:]
                if ok:
                    out.append((c, d))
            if out:
                return out
        return out

    def ask(self, cmd, data=b"", want=None, t=1.5):
        self.s.reset_input_buffer(); self.buf = b""
        self.s.write(frame(cmd, data))
        t_end = time.time() + t; got = []
        while time.time() < t_end:
            for c, d in self.frames(t_end - time.time()):
                got.append((c, d))
                if want is None or c == want:
                    return c, d, got
        return None, None, got


def board_info(g):
    c, d, _ = g.ask(CMD["BOARD_INFO"], want=CMD["BOARD_INFO"])
    if d is None:
        return None
    fw = struct.unpack_from("<H", d, 1)[0]
    return dict(raw=d.hex(" "), board=d[0], fw_raw=fw, fw=f"{fw // 1000}.{(fw % 1000) // 10:02d}b{fw % 10}")


def realtime(g):
    c, d, _ = g.ask(CMD["REALTIME_DATA"], want=CMD["REALTIME_DATA"], t=0.5)
    if d is None:
        return None
    r = dict(len=len(d))
    if len(d) >= 53:                                 # 2.4 layout
        r["angle"] = [round(v * ANGLE_UNIT, 2) for v in struct.unpack_from("<3h", d, 32)]
        r["rc_angle"] = [round(v * ANGLE_UNIT, 2) for v in struct.unpack_from("<3h", d, 38)]
        r["err"] = d[48]; r["bat_V"] = struct.unpack_from("<H", d, 49)[0] / 100; r["motors_on"] = d[51] & 1
        r["err_ext"] = struct.unpack_from("<H", d, 14)[0]; r["i2c_err"] = struct.unpack_from("<H", d, 46)[0]
    return r


def read_params(g):
    c, d, _ = g.ask(CMD["READ_PARAMS"], bytes([0]), want=CMD["READ_PARAMS"])
    if d is None or len(d) != struct.calcsize(FMT24):
        sys.exit(f"READ_PARAMS: unexpected reply length {None if d is None else len(d)} (2.4 layout needs {struct.calcsize(FMT24)})")
    return d, dict(zip([n for n, _ in L24], struct.unpack(FMT24, d)))


def main():
    port, act = sys.argv[1], sys.argv[2]
    g = Bgc(port)
    try:
        if act == "info":
            print("BOARD_INFO:", board_info(g))
            print("REALTIME  :", realtime(g))
        elif act == "params":
            raw, p = read_params(g)
            print("raw:", raw.hex(" "))
            for k, v in p.items():
                print(f"  {k:24s} {v}")
        elif act == "restore":
            raw, p = read_params(g)
            new = dict(p); new.update(OLD22); new["PROFILE_ID"] = 0
            diff = [(k, p[k], new[k]) for k in p if p[k] != new[k]]
            print(f"{len(diff)} fields differ from the 2.2b2 values:")
            for k, a, b in diff:
                print(f"  {k:24s} {a:>6} -> {b}")
            if "--write" in sys.argv:
                data = struct.pack(FMT24, *[new[n] for n, _ in L24])
                c, d, got = g.ask(CMD["WRITE_PARAMS"], data, want=None, t=2.0)
                print("WRITE_PARAMS reply:", [(x, y.hex(" ")) for x, y in got])
                time.sleep(0.5)
                raw2, p2 = read_params(g)
                bad = [k for k in OLD22 if p2[k] != OLD22[k]]
                print("read back:", "all restored fields match" if not bad else f"MISMATCH {[(k, p2[k], OLD22[k]) for k in bad]}")
        elif act in ("calib-acc", "calib-gyro"):
            c, d, got = g.ask(CMD["CALIB_ACC" if act == "calib-acc" else "CALIB_GYRO"], want=None, t=8.0)
            print(act, "reply:", [(x, y.hex(" ")) for x, y in got])
            time.sleep(1.0); print("REALTIME:", realtime(g))
        elif act == "step":
            deg = float(sys.argv[3]) if len(sys.argv) > 3 else 15.0
            sp = int(60.0 / SPEED_UNIT)
            t0 = time.time(); sent = rel = False; last = 0
            while time.time() - t0 < 6.0:
                t = time.time() - t0
                if not sent and t > 1.0:
                    g.s.write(frame(CMD["CONTROL"], struct.pack("<B6h", 2, sp, 0, sp, int(round(-deg / ANGLE_UNIT)), 0, 0)))
                    sent = True; print(f"{t:4.1f} s  >>> CONTROL pitch {deg} (BGC sign: beam down = negative, as lidar_hw PITCH_SIGN -1)")
                if not rel and t > 4.0:
                    g.s.write(frame(CMD["CONTROL"], struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0))); rel = True
                    print(f"{t:4.1f} s  >>> release")
                if t - last > 0.2:
                    print(f"{t:4.1f} s  {realtime(g)}"); last = t
        else:
            sys.exit("unknown action")
    finally:
        try:
            g.s.write(frame(CMD["CONTROL"], struct.pack("<B6h", 0, 0, 0, 0, 0, 0, 0))) if act == "step" else None
        finally:
            g.s.close()


if __name__ == "__main__":
    main()
