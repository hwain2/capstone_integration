# Read the lidar gimbal BGC flash through its Optiboot bootloader (READ ONLY: sync, signature, load address, read page,
# leave) and compare it with what was written on 2026-12-07 after the chip erase:
#   SimpleBGC_2_40b8.hex (app 0x0000-0x7127 + motor sine table 0x79AA-0x7AA9) and optiboot_atmega328.hex (0x7E00-);
#   every other byte must still be 0xFF.
# Opening the port resets the board. While the bootloader runs (about 5 s) the motors are off (with 12 V the gimbal
# goes limp), then the app starts again and levels the gimbal.
#   python3 bgc_flash_check.py /dev/ttyACM0 SimpleBGC_2_40b8.hex optiboot_atmega328.hex
import hashlib, sys, time
import serial

FLASH, PAGE = 32768, 128
INSYNC, OK, EOP = 0x14, 0x10, 0x20


def load_hex(path):
    mem, base = {}, 0
    for ln in open(path):
        ln = ln.strip()
        if not ln.startswith(":"):
            continue
        b = bytes.fromhex(ln[1:])
        if sum(b) & 0xFF:
            sys.exit(f"{path}: bad checksum in {ln[:24]}")
        n, addr, typ, data = b[0], (b[1] << 8) | b[2], b[3], b[4:4 + b[0]]
        if typ == 0:
            for i, x in enumerate(data):
                mem[base + addr + i] = x
        elif typ == 2:
            base = ((data[0] << 8) | data[1]) << 4
        elif typ == 4:
            base = ((data[0] << 8) | data[1]) << 16
        elif typ == 1:
            break
    return mem


class Stk:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.3)

    def reset(self):                                   # same pulse as avrdude -c arduino
        self.s.dtr = False; self.s.rts = False; time.sleep(0.25)
        self.s.dtr = True; self.s.rts = True; time.sleep(0.12)   # > 66 ms start-up delay (LFUSE 0xFF)
        self.s.reset_input_buffer()

    def sync(self):
        for _ in range(4):
            self.s.write(bytes([0x30, EOP]))
            r = self.s.read(2)
            if r == bytes([INSYNC, OK]):
                return True
            time.sleep(0.05); self.s.reset_input_buffer()
        return False

    def cmd(self, data, n_reply):
        self.s.write(bytes(data) + bytes([EOP]))
        r = self.s.read(n_reply + 2)
        if len(r) != n_reply + 2 or r[0] != INSYNC or r[-1] != OK:
            raise IOError(f"command {bytes(data).hex()} -> reply {r[:16].hex()} ({len(r)} bytes)")
        return r[1:-1]


def main():
    port, app_hex, boot_hex = sys.argv[1:4]
    app, boot = load_hex(app_hex), load_hex(boot_hex)
    both = set(app) & set(boot)
    if both:
        sys.exit(f"the two files overlap at {len(both)} bytes, e.g. 0x{min(both):04X}")
    exp = bytearray(b"\xff" * FLASH)
    for m in (boot, app):
        for a, x in m.items():
            exp[a] = x
    print(f"expected: app {len(app)} bytes 0x{min(app):04X}-0x{max(app):04X}, bootloader {len(boot)} bytes "
          f"0x{min(boot):04X}-0x{max(boot):04X}, rest 0xFF", flush=True)

    stk = Stk(port)
    got = None
    for attempt in range(1, 4):
        stk.reset()
        if stk.sync():
            got = attempt; break
        print(f"no bootloader answer on reset {attempt}", flush=True)
    if got is None:
        stk.s.close(); sys.exit("RESULT: bootloader did not answer (Optiboot missing or damaged?)")
    t0 = time.time()
    img = bytearray()
    try:
        sig = stk.cmd([0x75], 3)
        ver = (stk.cmd([0x41, 0x81], 1)[0], stk.cmd([0x41, 0x82], 1)[0])
        print(f"bootloader answered on reset {got}: signature {sig.hex()} (m328p = 1e950f), Optiboot {ver[0]}.{ver[1]}",
              flush=True)
        for a in range(0, FLASH, PAGE):
            w = a // 2
            stk.cmd([0x55, w & 0xFF, w >> 8], 0)
            img += stk.cmd([0x74, 0, PAGE, 0x46], PAGE)
    finally:
        try:
            stk.cmd([0x51], 0)                         # leave: watchdog reset -> app starts
        except Exception as e:
            print("leave:", e)
        stk.s.close()
    print(f"read {len(img)} bytes in {time.time() - t0:.1f} s", flush=True)
    open("/tmp/bgc_flash_read.bin", "wb").write(img)

    region = {"app": set(a for a in app if a < 0x7800), "sine table": set(a for a in app if a >= 0x7800),
              "bootloader": set(boot)}
    def where(a):
        for k, s in region.items():
            if a in s:
                return k
        return "blank (0xFF)"
    bad = [a for a in range(FLASH) if img[a] != exp[a]]
    per = {}
    for a in bad:
        per[where(a)] = per.get(where(a), 0) + 1
    print(f"md5 read {hashlib.md5(img).hexdigest()}  expected {hashlib.md5(exp).hexdigest()}")
    for k in list(region) + ["blank (0xFF)"]:
        n = len(region[k]) if k in region else FLASH - sum(len(s) for s in region.values())
        print(f"  {k:13s} {n:6d} bytes, different {per.get(k, 0)}")
    for a in bad[:12]:
        print(f"    0x{a:04X} [{where(a)}] read {img[a]:02X} expected {exp[a]:02X}")
    print("RESULT:", "flash matches exactly" if not bad else f"{len(bad)} bytes differ")


main()
