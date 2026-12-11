# -*- coding: utf-8 -*-
"""
S500 최종 검증 + 결과물 내보내기 (사양서 8장 6~7단계)

먼저 S500_Base, S500_Payload, S500_FrontMount, S500_RearMount, S500_BatteryCradle, S500_JetsonPlate를
실행해 둔 상태에서 실행합니다. 설계(형상, 매개변수)는 바꾸지 않습니다. 화면 캡처 때 잠깐 숨긴 부품은 되돌립니다.

검사
  1. 질량/CG: 전체, 묶음별(기체/탑재물/마운트), 부품별 + 사용자 매개변수 전체(설명의 [출처] 포함)
  2. 물리 간섭: 기체, 탑재물, 마운트 전체. 기체 공식 CAD끼리(나사-구멍)는 따로 셈.
     Jetson(바디 약 1900개)은 다른 바디와 외곽 상자가 겹치는 것만 직접 교집합 계산.
  3. 시야/확보 공간: 저장된 시야 바디 전체 + 스윕
       A8 mini 피치 +25 ~ -90 (5도 간격), 라이다 빔 피치 0 ~ -90 (5도), 광통신 원뿔 반각 30 ~ 75 (5도)
  4. 여유 치수: 프롭 회전면과 부품 최소 거리, 지면과 최저점
내보내기
  출력 방향으로 돌린 STL (원점 가운데, 베드 Z=0, 방향별 오버행 면적), 부품별 STEP(조립 위치),
  마운트 전체 STEP, 최종 화면 캡처, 전체 조립 Fusion 파일(.f3d)
결과: output/final_report.json, output/stl, output/step, output/f3d, output/final_*.png
좌표/단위는 다른 스크립트와 같음 (+X 기수, +Y 좌측, +Z 위, 원점 상하판 중간, mm).
"""

import adsk.core
import adsk.fusion
import traceback
import math
import os
import json
import time
import datetime
import importlib.util
import struct

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
OUT_DIR = os.path.join(SCRIPT_DIR, 'output')
SCRIPTS = os.path.dirname(SCRIPT_DIR)
SHOW_MESSAGE = True
DO_EXPORT = True
DO_SWEEP = True
DO_SHOTS = True
BED_MM = 256.0
HIT_MM3 = 0.5          # 시야 가림으로 볼 최소 겹침 부피

# 출력 부품: (컴포넌트, 파일 이름, 개수, 출력 방향, 설명)
PRINT_PARTS = [
    ('M_FrontPlate', 'M_FrontPlate', 1, 'none', '밑면(탑재물 다는 면)을 베드에'),
    ('M_FrontCap', 'M_FrontCap', 1, 'flip', '윗면을 베드에 (뒤집음)'),
    ('M_RearMount', 'M_RearMount', 1, 'none', '밑면(짐벌 다는 면)을 베드에'),
    ('M_CradleRail_L', 'M_CradleRail', 2, 'flip', '위 턱 면을 베드에 (뒤집음). 같은 파일로 2개, 하나는 180도 돌려 반대쪽에 씀'),
    ('M_CradleSaddle_LF', 'M_CradleSaddle', 4, 'none', '밑면을 베드에. 같은 파일로 4개'),
    ('M_BatterySpacer', 'M_BatterySpacer', 1, 'side', '옆면을 베드에'),
    ('M_JetsonPlate', 'M_JetsonPlate', 1, 'flip', '윗면을 베드에 (뒤집음)'),
    ('M_JetsonCaseTray', 'M_JetsonCaseTray', 1, 'none', '바닥을 베드에 (벽이 위로)'),
    ('M_JetsonCaseLid', 'M_JetsonCaseLid', 1, 'flip', '윗면을 베드에 (뒤집음)'),
    ('M_JetsonPillar', 'M_JetsonPillar', 4, 'none', '발을 베드에 (세워서). 같은 파일로 4개'),
    ('M_DownCamBase', 'M_DownCamBase', 1, 'flip', '앞쪽 판에 닿는 윗면을 베드에 (뒤집음, 핀이 위로)'),
]

# 회전 (출력 방향 후보). 모두 회전만 하므로 삼각형 감김 방향 유지.
ROT = {
    'none': lambda p: (p[0], p[1], p[2]),
    'flip': lambda p: (p[0], -p[1], -p[2]),     # X축 180도
    'side': lambda p: (p[0], -p[2], p[1]),      # X축 +90도 (원래 +Y 면이 위)
    'side2': lambda p: (p[0], p[2], -p[1]),     # X축 -90도
    'end': lambda p: (p[2], p[1], -p[0]),       # Y축 +90도
    'end2': lambda p: (-p[2], p[1], p[0]),      # Y축 -90도
}

# 업체 공식 STEP을 불러온 탑재물 (같은 부품 안의 겹침은 업체 CAD 내부로 셈)
VENDOR_TOPS = ('P_DownCamera', 'P_Jetson')
DO_F3D = True

# 시야 바디 이름 앞부분 -> 그 센서 자신 (가림 검사에서 제외)
SENSOR_OF = (('FOV_A8', ('P_A8mini',)), ('FOV_TF02', ('P_LidarGimbal',)), ('FOV_OpticalGimbal', ('P_OpticalGimbal',)),
             ('FOV_DownCamera', ('P_DownCamera', 'P_DownCameraStandoffs')), ('KeepOut_BatterySlide', ('B_Battery',)),
             ('KeepOut_JetsonEnvelope', ('P_Jetson',)), ('KeepOut_JetsonFan', ('P_Jetson',)))


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def children(o):
    occs = o.childOccurrences if hasattr(o, 'childOccurrences') else o.occurrences
    return [occs.item(i) for i in range(occs.count)]


def child_by_comp(o, name):
    for c in children(o):
        if c.component.name == name:
            return c
    return None


def bb_mm(bb):
    return (bb.minPoint.x * 10, bb.minPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.x * 10, bb.maxPoint.y * 10, bb.maxPoint.z * 10)


def bb_union(a, b):
    if a is None:
        return tuple(b)
    return (min(a[0], b[0]), min(a[1], b[1]), min(a[2], b[2]), max(a[3], b[3]), max(a[4], b[4]), max(a[5], b[5]))


def overlaps(q, r, m=0.5):
    return (q[0] < r[3] + m and q[3] > r[0] - m and q[1] < r[4] + m and q[4] > r[1] - m
            and q[2] < r[5] + m and q[5] > r[2] - m)


def r1(v, n=1):
    return round(v, n)


def short_path(path):
    segs = path.split('+')
    return '+'.join(segs[1:]) if len(segs) > 1 else path


# ---------------------------------------------------------------------------
# STL 읽기/쓰기 (Fusion이 쓴 이진 STL을 읽어 출력 방향으로 돌려서 다시 씀)
# ---------------------------------------------------------------------------
def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * n:
        raise RuntimeError('이진 STL이 아님: ' + path)
    tris = []
    for i in range(n):
        v = struct.unpack_from('<12f', data, 84 + 50 * i)
        tris.append(((v[3], v[4], v[5]), (v[6], v[7], v[8]), (v[9], v[10], v[11])))
    return tris


def tri_normal(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    ln = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (nx / ln, ny / ln, nz / ln, ln / 2.0) if ln > 0 else (0.0, 0.0, 0.0, 0.0)


def oriented(tris, key):
    f = ROT[key]
    pts = [(f(a), f(b), f(c)) for a, b, c in tris]
    xs = [p[i][0] for p in pts for i in range(3)]
    ys = [p[i][1] for p in pts for i in range(3)]
    zs = [p[i][2] for p in pts for i in range(3)]
    ox, oy, oz = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0, min(zs)
    out = [tuple((v[0] - ox, v[1] - oy, v[2] - oz) for v in t) for t in pts]
    size = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    over = bed = 0.0
    for a, b, c in out:
        nx, ny, nz, ar = tri_normal(a, b, c)
        lo = min(a[2], b[2], c[2])
        hi = max(a[2], b[2], c[2])
        if nz < -0.99 and hi < 0.05:
            bed += ar
        elif nz < -0.7071 and lo > 0.3:
            over += ar
    return out, {'size_mm': [r1(s) for s in size], 'overhang_mm2': r1(over, 0), 'bed_contact_mm2': r1(bed, 0)}


def write_stl(path, tris, name):
    with open(path, 'wb') as f:
        f.write(('S500 ' + name).encode('ascii', 'replace')[:80].ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            nx, ny, nz, _ = tri_normal(a, b, c)
            f.write(struct.pack('<12fH', nx, ny, nz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 0))


# ---------------------------------------------------------------------------
def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    B = None
    timing = {}
    t_all = time.time()
    try:
        B = load_mod('S500_Base_lib', os.path.join(SCRIPTS, 'S500_Base', 'S500_Base.py'))
        Pm = load_mod('S500_Payload_lib', os.path.join(SCRIPTS, 'S500_Payload', 'S500_Payload.py'))
        Mm = load_mod('S500_Models_lib', os.path.join(SCRIPTS, 'S500_Payload', 'S500_Models.py'))
        B.OUT_DIR = OUT_DIR
        G = Pm.Geo(B)
        tbm = B.tbm()
        INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType

        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        occs = {o.component.name: o for o in children(root)}
        for nm in ('S500_BASE', 'S500_PAYLOAD', 'S500_MOUNTS', 'S500_FOV'):
            if nm not in occs:
                raise RuntimeError(nm + '가 없습니다. 앞 단계 스크립트를 먼저 실행하세요.')
        base, pay, mounts, fov = occs['S500_BASE'], occs['S500_PAYLOAD'], occs['S500_MOUNTS'], occs['S500_FOV']
        notes = []

        def pv(name, unit, default=None):
            p = design.userParameters.itemByName(name)
            if p is None:
                if default is None:
                    raise RuntimeError('매개변수 없음: ' + name)
                return default
            if unit == 'mm':
                return p.value * 10.0
            if unit == 'deg':
                return math.degrees(p.value)
            return p.value

        dz = -B.CAD_FRAME_PLATE_MID_Y
        z_rod_c = B.CAD_FRAME_ROD_CENTER_Y + dz
        z_ground = B.CAD_FRAME_GROUND_Y + dz

        # ---------------- 0. 매개변수 ----------------
        params = []
        ups = design.userParameters
        for i in range(ups.count):
            p = ups.item(i)
            params.append({'name': p.name, 'expression': p.expression, 'unit': p.unit, 'comment': p.comment})

        # ---------------- 1. 질량 / CG ----------------
        t0 = time.time()

        def pprops(o):
            pp = o.physicalProperties
            c = pp.centerOfMass
            return pp.mass * 1000.0, (c.x * 10.0, c.y * 10.0, c.z * 10.0)

        groups = {}
        tm = 0.0
        mom = [0.0, 0.0, 0.0]
        for rn, ro in (('S500_BASE', base), ('S500_PAYLOAD', pay), ('S500_MOUNTS', mounts)):
            m, c = pprops(ro)
            groups[rn] = {'mass_g': r1(m), 'cg_mm': [r1(v, 2) for v in c]}
            tm += m
            for k in range(3):
                mom[k] += m * c[k]
        cg = [mom[k] / tm for k in range(3)]
        rows = {}

        def add_row(key, rn, m, c):
            r = rows.setdefault(key, {'root': rn, 'mass_g': 0.0, 'mom': [0.0, 0.0, 0.0], 'count': 0})
            r['mass_g'] += m
            r['count'] += 1
            for k in range(3):
                r['mom'][k] += m * c[k]

        for rn, ro in (('S500_BASE', base), ('S500_PAYLOAD', pay), ('S500_MOUNTS', mounts)):
            for c in children(ro):
                cn = c.component.name
                if cn == 'B_Frame_CAD' and c.childOccurrences.count:
                    asm = c.childOccurrences.item(0)
                    for sub in children(asm):
                        m, cc = pprops(sub)
                        add_row('frame/' + B.frame_group(sub.name), rn, m, cc)
                    continue
                m, cc = pprops(c)
                add_row(cn, rn, m, cc)
        mass_rows = []
        for k, r in rows.items():
            mm_ = r['mass_g']
            mass_rows.append({'item': k, 'root': r['root'], 'count': r['count'], 'mass_g': r1(mm_, 2),
                              'cg_mm': [r1(r['mom'][i] / mm_, 1) if mm_ > 0 else 0.0 for i in range(3)]})
        timing['mass'] = r1(time.time() - t0)

        # ---------------- 이름 지도 (컴포넌트 이름 -> 묶음/최상위 부품) ----------------
        comp_root, comp_top = {}, {}
        for ro in (base, pay, mounts, fov):
            rn = ro.component.name
            for top in children(ro):
                tn = top.component.name
                stack = [top]
                while stack:
                    o = stack.pop()
                    comp_root.setdefault(o.component.name, rn)
                    comp_top.setdefault(o.component.name, tn)
                    for i in range(o.childOccurrences.count):
                        stack.append(o.childOccurrences.item(i))

        def owner(label):
            head = label.rsplit('/', 1)[0] if '/' in label else label
            if '+' in head:
                segs = head.split('+')
                return segs[0].split(':')[0], segs[1].split(':')[0]
            if head in comp_root:
                return comp_root[head], comp_top.get(head, head)
            if ':' in head:
                return head.split(':')[0], ''
            return '?', head

        # ---------------- 바디 목록 (보이는 것만) ----------------
        t0 = time.time()

        def collect(ro):
            out = []
            rn = ro.component.name
            for top in children(ro):
                if not top.isLightBulbOn:
                    continue
                tn = top.component.name
                stack = [top]
                while stack:
                    o = stack.pop()
                    if not o.isLightBulbOn:
                        continue
                    for i in range(o.bRepBodies.count):
                        b = o.bRepBodies.item(i)
                        try:
                            if not b.isSolid or not b.isLightBulbOn:
                                continue
                            q = bb_mm(b.boundingBox)
                        except Exception:
                            continue
                        out.append({'body': b, 'bb': q, 'root': rn, 'top': tn, 'path': o.fullPathName, 'name': b.name})
                    for i in range(o.childOccurrences.count):
                        stack.append(o.childOccurrences.item(i))
            return out

        pool = collect(base) + collect(pay) + collect(mounts)
        fov_bodies = []
        for b in B.walk_bodies(fov, []):
            try:
                if b.isSolid:
                    fov_bodies.append(b)
            except Exception:
                pass
        timing['collect'] = r1(time.time() - t0)

        def inter_vol(body_a, tool):
            t = tbm.copy(body_a)
            tbm.booleanOperation(t, tool, INTER)
            return t.volume * 1000.0

        def hits_for(tool, exclude_tops, lst):
            tq = bb_mm(tool.boundingBox)
            res, errs = [], []
            for x in lst:
                if x['top'] in exclude_tops or not overlaps(x['bb'], tq, 0.0):
                    continue
                try:
                    v = inter_vol(x['body'], tool)
                except Exception:
                    errs.append(short_path(x['path']) + '/' + x['name'])
                    continue
                if v > HIT_MM3:
                    q = x['bb']
                    res.append({'top': x['top'], 'path': short_path(x['path']), 'name': x['name'], 'vol_mm3': r1(v),
                                'center': [r1((q[0] + q[3]) / 2, 0), r1((q[1] + q[4]) / 2, 0), r1((q[2] + q[5]) / 2, 0)]})
            return res, errs

        # ---------------- 2. 물리 간섭 ----------------
        t0 = time.time()
        ents = []
        for ro in (base, pay, mounts):
            for c in children(ro):
                if c.component.name == 'P_Jetson' or not c.isLightBulbOn:
                    continue
                ents.append(c)
        raw = B.check_interference(design, ents, B.entity_label)
        physical, expected, inter_errs = [], [], []
        vendor_internal = 0
        vendor_by = {}
        for r_ in raw:
            if 'error' in r_:
                inter_errs.append(r_['error'])
                continue
            a, b_, v = r_['a'], r_['b'], r_['volume_mm3']
            ra, ta = owner(a)
            rb, tb_ = owner(b_)
            # 업체 공식 CAD 안에서 생긴 겹침 (나사-구멍, 렌즈-고정링 등): 우리 설계와 무관, 따로 셈
            if (ra == 'S500_BASE' and rb == 'S500_BASE') or (ta == tb_ and ta in VENDOR_TOPS):
                vendor_internal += 1
                k_ = 'S500_BASE' if ra == 'S500_BASE' and rb == 'S500_BASE' else ta
                vendor_by[k_] = vendor_by.get(k_, 0) + 1
                continue
            post_arm = ((('Post_M2.5' in a or 'ArmScrew' in a) and ('ARM-S500' in b_.upper() or 'S500-JIBI' in b_.upper() or 'TOP-PLATE' in b_.upper())) or
                        (('Post_M2.5' in b_ or 'ArmScrew' in b_) and ('ARM-S500' in a.upper() or 'S500-JIBI' in a.upper() or 'TOP-PLATE' in a.upper())))
            lid_screw = (('LidScrew' in a and 'JetsonCaseTray' in b_) or ('LidScrew' in b_ and 'JetsonCaseTray' in a))
            if post_arm and v < 40:
                expected.append({'what': 'Jetson 판 스탠드오프 수나사 <-> 암 나사 구멍 (원래 암 나사 자리)', 'a': a, 'b': b_, 'volume_mm3': v})
            elif lid_screw and v < 5:
                expected.append({'what': 'Jetson 케이스 덮개 나사 <-> 벽 나사 구멍 Ø2.5 (셀프 태핑 자리)', 'a': a, 'b': b_, 'volume_mm3': v})
            else:
                physical.append({'a': a, 'b': b_, 'a_owner': ta, 'b_owner': tb_, 'volume_mm3': v})
        timing['interference'] = r1(time.time() - t0)

        # Jetson: 다른 바디와 외곽 상자가 겹치는 것만 직접 교집합
        t0 = time.time()
        jet_list = [x for x in pool if x['top'] == 'P_Jetson']
        jet_bb = None
        for x in jet_list:
            jet_bb = bb_union(jet_bb, x['bb'])
        jet_checked, jet_errs = 0, 0
        if jet_bb is not None:
            others = [x for x in pool if x['top'] != 'P_Jetson' and overlaps(x['bb'], jet_bb)]
            for jx in jet_list:
                near = [o for o in others if overlaps(jx['bb'], o['bb'])]
                if not near:
                    continue
                jet_checked += 1
                for o in near:
                    try:
                        v = inter_vol(jx['body'], tbm.copy(o['body']))
                    except Exception:
                        jet_errs += 1
                        continue
                    if v <= 0.05:
                        continue
                    jp = short_path(jx['path']).upper()
                    rec = {'a': short_path(o['path']) + '/' + o['name'], 'b': 'P_Jetson/' + short_path(jx['path']) + '/' + jx['name'],
                           'volume_mm3': r1(v)}
                    mine = o['top'] in ('M_JetsonHardware', 'M_JetsonCaseTray', 'M_JetsonCaseLid')
                    if ('WIFI_ANT' in jp or 'P3526' in jp or 'COAXIAL' in jp) and mine:
                        rec['what'] = 'Wi-Fi 안테나/동축선 원래 자리 (받침대에 붙어 있던 것, 다른 자리로 옮겨 붙임)'
                        expected.append(rec)
                    elif '155-0900' in jp and mine:
                        rec['what'] = '원래 보드 고정 나사 자리 (같은 자리에 새 스탠드오프)'
                        expected.append(rec)
                    elif 'WIRE_FAN' in jp and mine and v < 30:
                        rec['what'] = '팬 전선 모델 (실물은 휘어서 정리)'
                        expected.append(rec)
                    else:
                        physical.append(rec)
        timing['jetson'] = r1(time.time() - t0)

        # ---------------- 3. 시야 / 확보 공간 ----------------
        t0 = time.time()
        fov_res = {}
        fov_expected = []
        fov_errs = []
        for fb in fov_bodies:
            nm = fb.name
            own = ()
            for pre, tops in SENSOR_OF:
                if nm.startswith(pre):
                    own = tops
                    break
            try:
                tool = tbm.copy(fb)
            except Exception:
                fov_errs.append('복사 실패: ' + nm)
                continue
            hs, es = hits_for(tool, own, pool)
            fov_errs += es
            keep = []
            for h in hs:
                if nm.startswith('KeepOut_BatterySlide') and h['top'] == 'M_BatterySpacer':
                    fov_expected.append(nm + ' <-> 배터리 위치 블록 (의도한 멈춤)')
                elif nm.startswith('KeepOut_JetsonEnvelope') and h['top'] == 'M_JetsonHardware' and 'JetsonStandoff' in h['name']:
                    fov_expected.append(nm + ' <-> ' + h['name'] + ' (보드를 받침)')
                elif nm.startswith('KeepOut_JetsonEnvelope') and h['top'] in ('M_JetsonCaseTray', 'M_JetsonCaseLid'):
                    fov_expected.append(nm + ' <-> ' + h['top'] + ' (외곽 상자 근사, 케이스가 보드를 감쌈. 실제 형상은 Jetson 검사로 확인)')
                else:
                    keep.append(h)
            fov_res[nm] = keep
        timing['fov'] = r1(time.time() - t0)

        sweeps = {}
        if DO_SWEEP:
            t0 = time.time()
            fm_saddle, fm_t, rm_t = pv('fm_saddle', 'mm'), pv('fm_t', 'mm'), pv('rm_t', 'mm')
            z_fm_bot = z_rod_c - fm_saddle - fm_t
            z_rm_bot = z_rod_c - fm_saddle - rm_t
            cam_c = (pv('a8_x', 'mm'), pv('a8_y', 'mm'), z_fm_bot + Mm.A8_CAM_Z)
            hf, vf, L = pv('a8_hfov', 'deg'), pv('a8_vfov', 'deg'), pv('fov_len', 'mm')
            a8 = []
            for pitch in range(25, -91, -5):
                f, r = Pm.heading(pitch)
                tool = G.pyramid(Pm.addv(cam_c, f, 27), f, r, hf, vf, L)
                hs, es = hits_for(tool, ('P_A8mini',), pool)
                a8.append({'pitch': pitch, 'hits': hs, 'errors': len(es)})
            sweeps['a8_pitch'] = a8
            tf_c = (pv('lg_x', 'mm'), pv('lg_y', 'mm'), z_fm_bot + Mm.GB_PITCH_Z)
            tfh, tfl = pv('tf_fov', 'deg') / 2.0, pv('tf_len', 'mm')
            tf = []
            for pitch in range(0, -91, -5):
                f, r = Pm.heading(pitch)
                tool = G.cone(Pm.addv(tf_c, f, Mm.TF_BODY_D / 2 + 1), f, tfh, tfl)
                hs, es = hits_for(tool, ('P_LidarGimbal',), pool)
                tf.append({'pitch': pitch, 'hits': hs, 'errors': len(es)})
            sweeps['tf02_pitch'] = tf
            og_apex = (pv('og_x', 'mm'), pv('og_y', 'mm'), z_rm_bot + Mm.GB_PITCH_Z - 25)
            og = []
            for half in range(30, 80, 5):
                tool = G.cone(og_apex, (0, 0, -1), half, 300.0)
                hs, es = hits_for(tool, ('P_OpticalGimbal',), pool)
                og.append({'half_deg': half, 'hits': hs, 'errors': len(es)})
            sweeps['optical_half_angle'] = og
            sweeps['geometry'] = {'a8_cam_center': [r1(v) for v in cam_c], 'tf02_pitch_axis': [r1(v) for v in tf_c],
                                  'optical_apex': [r1(v) for v in og_apex], 'a8_fov_deg': [r1(hf), r1(vf)], 'tf_beam_deg': r1(2 * tfh)}
            timing['sweep'] = r1(time.time() - t0)

        # ---------------- 4. 여유 치수 ----------------
        t0 = time.time()
        clear = {'ground_z': r1(z_ground, 2)}
        lows = {}
        for x in pool:
            if x['root'] in ('S500_PAYLOAD', 'S500_MOUNTS'):
                lows[x['top']] = min(lows.get(x['top'], 1e9), x['bb'][2])
        clear['lowest_z_by_part'] = {k: r1(v, 1) for k, v in sorted(lows.items(), key=lambda kv: kv[1])}
        if lows:
            lk = min(lows, key=lows.get)
            clear['ground_clearance_mm'] = {'part': lk, 'mm': r1(lows[lk] - z_ground, 1)}
        mmgr = app.measureManager
        discs = [x for x in pool if x['top'] == 'B_PropDiscs']
        targets = [x for x in pool if (x['root'] in ('S500_PAYLOAD', 'S500_MOUNTS') and x['top'] != 'P_Jetson')
                   or x['top'] in ('B_GPS_M10', 'B_GPS_Mast', 'B_Antenna')]
        for fb in fov_bodies:
            if fb.name.startswith('KeepOut_JetsonEnvelope'):
                targets.append({'body': fb, 'bb': bb_mm(fb.boundingBox), 'top': 'P_Jetson (외곽 상자)', 'name': fb.name})
        prop_min = {}
        meas_errs = 0
        for d in discs:
            q = d['bb']
            cx, cy, R, zc = (q[0] + q[3]) / 2, (q[1] + q[4]) / 2, (q[3] - q[0]) / 2, (q[2] + q[5]) / 2
            for t in targets:
                s = t['bb']
                dxy = math.hypot(max(s[0] - cx, 0, cx - s[3]), max(s[1] - cy, 0, cy - s[4]))
                dzv = max(s[2] - zc, 0, zc - s[5])
                if dxy - R > 100 or dzv > 100:
                    continue
                try:
                    dist = mmgr.measureMinimumDistance(d['body'], t['body']).value * 10.0
                except Exception:
                    meas_errs += 1
                    continue
                k = t['top']
                if k not in prop_min or dist < prop_min[k]['mm']:
                    prop_min[k] = {'mm': r1(dist, 1), 'disc': d['name']}
        clear['prop_disc_min_distance'] = dict(sorted(prop_min.items(), key=lambda kv: kv[1]['mm']))
        clear['measure_errors'] = meas_errs
        timing['clearance'] = r1(time.time() - t0)

        # 배터리 조정 범위
        bat_x, bat_l, m_bat = pv('bat_x', 'mm'), pv('bat_l', 'mm'), pv('m_bat', '', 499.0)
        stop_x = pv('rmc_stop_x', 'mm', -112.0)
        slot_end = pv('fm_x', 'mm') - pv('fm_len', 'mm') / 2 + pv('fm_slot_len', 'mm')
        bx_min, bx_max = stop_x + bat_l / 2, slot_end - bat_l / 2
        battery = {'bat_x': r1(bat_x), 'allowed_bat_x': [r1(bx_min), r1(bx_max)], 'spacer_mm': r1((bat_x - bat_l / 2) - stop_x),
                   'bat_x_for_cg_zero': r1(bat_x - tm * cg[0] / m_bat),
                   'cg_x_shift_range_mm': [r1(m_bat * (bx_min - bat_x) / tm, 2), r1(m_bat * (bx_max - bat_x) / tm, 2)]}

        # ---------------- 5. 내보내기 ----------------
        prints, steps = [], []
        if DO_EXPORT:
            t0 = time.time()
            em = design.exportManager
            stl_dir = os.path.join(OUT_DIR, 'stl')
            step_dir = os.path.join(OUT_DIR, 'step')
            for d_ in (stl_dir, step_dir):
                os.makedirs(d_, exist_ok=True)
                for fn in os.listdir(d_):
                    try:
                        os.remove(os.path.join(d_, fn))
                    except Exception:
                        pass
            for cn, fname, n, key, note in PRINT_PARTS:
                occ = child_by_comp(mounts, cn)
                if occ is None:      # Jetson 판 또는 케이스 중 하나만 있음
                    continue
                bodies = [b for b in B.walk_bodies(occ, []) if b.isSolid]
                if not bodies:
                    notes.append('바디 없음: ' + cn)
                    continue
                body = bodies[0]
                if cn == 'M_BatterySpacer':
                    fname = '{}_{:.1f}mm'.format(fname, battery['spacer_mm'])
                out_name = fname + ('_x{}'.format(n) if n > 1 else '') + '.stl'
                tmp = os.path.join(stl_dir, '_tmp_' + cn + '.stl')
                try:
                    o_ = em.createSTLExportOptions(body, tmp)
                    o_.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                    o_.isBinaryFormat = True
                    em.execute(o_)
                    tris = read_stl(tmp)
                    os.remove(tmp)
                    cands = {}
                    chosen = None
                    for k_ in ROT:
                        pts, st = oriented(tris, k_)
                        cands[k_] = st
                        if k_ == key:
                            chosen = pts
                    write_stl(os.path.join(stl_dir, out_name), chosen, out_name)
                    st = cands[key]
                    best = min(cands, key=lambda k_: cands[k_]['overhang_mm2'])
                    prints.append({'component': cn, 'file': out_name, 'count': n, 'orientation': key, 'how': note,
                                   'mass_g_each': r1(body.physicalProperties.mass * 1000.0), 'triangles': len(tris),
                                   'print_size_mm': st['size_mm'], 'fits_bed': max(st['size_mm']) <= BED_MM,
                                   'overhang_mm2': st['overhang_mm2'], 'bed_contact_mm2': st['bed_contact_mm2'],
                                   'least_overhang_orientation': best, 'all_orientations': cands})
                except Exception:
                    notes.append('STL 실패: ' + cn + ' ' + traceback.format_exc().splitlines()[-1])
            for cn, fname in (('M_FrontPlate', 'M_FrontPlate'), ('M_FrontCap', 'M_FrontCap'), ('M_RearMount', 'M_RearMount'),
                              ('M_CradleRail_L', 'M_CradleRail'), ('M_CradleSaddle_LF', 'M_CradleSaddle'),
                              ('M_BatterySpacer', 'M_BatterySpacer'), ('M_JetsonPlate', 'M_JetsonPlate'),
                              ('M_JetsonCaseTray', 'M_JetsonCaseTray'), ('M_JetsonCaseLid', 'M_JetsonCaseLid'),
                              ('M_JetsonPillar', 'M_JetsonPillar'), ('M_DownCamBase', 'M_DownCamBase')):
                occ = child_by_comp(mounts, cn)
                if occ is None:
                    continue
                p_ = os.path.join(step_dir, fname + '.step')
                try:
                    em.execute(em.createSTEPExportOptions(p_, occ.component))
                    steps.append(os.path.basename(p_))
                except Exception:
                    notes.append('STEP 실패: ' + cn)
            try:
                p_ = os.path.join(step_dir, 'S500_MOUNTS_assembly.step')
                em.execute(em.createSTEPExportOptions(p_, mounts.component))
                steps.append(os.path.basename(p_))
            except Exception:
                notes.append('STEP 실패: S500_MOUNTS')
            timing['export'] = r1(time.time() - t0)

        # ---------------- 화면 ----------------
        shots = []
        if DO_SHOTS:
            t0 = time.time()
            vp = app.activeViewport
            try:
                vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
            except Exception:
                pass
            state = {o.component.name: o.isLightBulbOn for o in children(root)}

            def shot(name, d, up=(0, 0, 1), tgt=(0, 0, -50)):
                for _ in range(2):
                    cam = vp.camera
                    cam.isSmoothTransition = False
                    cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
                    t_ = adsk.core.Point3D.create(tgt[0] / 10, tgt[1] / 10, tgt[2] / 10)
                    v = adsk.core.Vector3D.create(*d)
                    v.normalize()
                    v.scaleBy(150.0)
                    cam.target = t_
                    cam.eye = adsk.core.Point3D.create(t_.x + v.x, t_.y + v.y, t_.z + v.z)
                    cam.upVector = adsk.core.Vector3D.create(*up)
                    cam.isFitView = True
                    vp.camera = cam
                    adsk.doEvents()
                    vp.refresh()
                p_ = os.path.join(OUT_DIR, name + '.png')
                ok = vp.saveAsImageFile(p_, 1600, 1200)
                shots.append(os.path.basename(p_) + ('' if ok else ' (저장 실패)'))

            try:
                for nm in ('S500_BASE', 'S500_PAYLOAD', 'S500_MOUNTS'):
                    occs[nm].isLightBulbOn = True
                fov.isLightBulbOn = False
                shot('final_iso', (1, 0.9, 0.7))
                shot('final_iso_rear', (-1, -0.9, 0.6))
                shot('final_side', (0, -1, 0))
                shot('final_front', (1, 0, 0))
                shot('final_top', (0, 0, 1), up=(1, 0, 0))
                shot('final_bottom', (0, 0, -1), up=(1, 0, 0))
                fov.isLightBulbOn = True
                shot('final_fov_iso', (1, -0.8, 0.5))
                fov.isLightBulbOn = False
                base.isLightBulbOn = False
                pay.isLightBulbOn = False
                shot('final_mounts_only', (1, 0.9, 0.7))
            finally:
                for o in children(root):
                    if o.component.name in state:
                        o.isLightBulbOn = state[o.component.name]
                try:
                    cam = vp.camera
                    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
                    vp.camera = cam
                    vp.fit()
                except Exception:
                    pass
            timing['shots'] = r1(time.time() - t0)

        # ---------------- Fusion 전체 조립 파일 (.f3d) ----------------
        f3d = {}
        if DO_F3D:
            t0 = time.time()
            f3d_dir = os.path.join(OUT_DIR, 'f3d')
            os.makedirs(f3d_dir, exist_ok=True)
            p_ = os.path.join(f3d_dir, 'S500_full_assembly.f3d')
            try:
                if os.path.exists(p_):
                    os.remove(p_)
                em_ = design.exportManager
                ok = em_.execute(em_.createFusionArchiveExportOptions(p_, root))
                f3d = {'file': os.path.basename(p_), 'ok': bool(ok),
                       'size_mb': r1(os.path.getsize(p_) / 1e6) if os.path.exists(p_) else 0.0}
            except Exception:
                notes.append('f3d 실패: ' + traceback.format_exc().splitlines()[-1])
            timing['f3d'] = r1(time.time() - t0)

        doc = app.activeDocument
        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'fusion_version': app.version,
            'document': {'name': doc.name, 'saved': bool(doc.isSaved), 'has_datafile': doc.dataFile is not None},
            'total': {'mass_g': r1(tm), 'cg_mm': [r1(v, 2) for v in cg]},
            'groups': groups,
            'mass_rows': sorted(mass_rows, key=lambda r: (r['root'], -r['mass_g'])),
            'battery': battery,
            'interference': {'entities': len(ents), 'physical': physical, 'expected': expected,
                             'vendor_cad_internal_pairs': vendor_internal, 'vendor_cad_internal_by': vendor_by, 'errors': inter_errs,
                             'jetson_bodies_checked': jet_checked, 'jetson_errors': jet_errs},
            'fov': {'hits': fov_res, 'expected': sorted(set(fov_expected)), 'errors': fov_errs[:20], 'error_count': len(fov_errs)},
            'sweeps': sweeps,
            'clearances': clear,
            'prints': prints,
            'steps': steps,
            'f3d': f3d,
            'screenshots': shots,
            'params': params,
            'pool_bodies': len(pool),
            'notes': notes,
            'timing_s': timing,
            'log': B._log,
        }
        timing['total'] = r1(time.time() - t_all)
        with open(os.path.join(OUT_DIR, 'final_report.json'), 'w', encoding='utf-8') as fh:
            json.dump(report, fh, ensure_ascii=False, indent=1)
        err = os.path.join(OUT_DIR, 'error.txt')
        if os.path.exists(err):
            os.remove(err)
        summary = {'mass_g': r1(tm), 'cg': [r1(v, 2) for v in cg], 'physical': len(physical), 'expected': len(expected),
                   'vendor_internal': vendor_internal, 'fov_blocked': {k: len(v) for k, v in fov_res.items() if v},
                   'prints': [(p['file'], p['print_size_mm'], p['overhang_mm2'], p['least_overhang_orientation']) for p in prints],
                   'steps': len(steps), 'shots': len(shots), 'f3d': f3d, 'vendor_by': vendor_by, 'notes': notes, 'timing': timing}
        print(json.dumps(summary, ensure_ascii=False))
        if SHOW_MESSAGE:
            ui.messageBox('최종 검증 완료\n질량 {:.0f} g, CG X {:.2f} Y {:.2f} Z {:.2f}\n물리 간섭 {}건\n결과: {}'.format(
                tm, cg[0], cg[1], cg[2], len(physical), OUT_DIR), 'S500_Final')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_Final')
        if not SHOW_MESSAGE:
            raise
