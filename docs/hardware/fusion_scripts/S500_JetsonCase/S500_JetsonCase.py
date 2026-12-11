# -*- coding: utf-8 -*-
"""
S500 Jetson 케이스 (Jetson 판 대신) - 공개 케이스를 드론용으로 고친 것, PETG 3D 프린팅

원본: "Jetson Orin Nano case for M.2 SSD with heatsink", MakerWorld 3445740 (CC BY-NC-SA 4.0, 비상업)
  바닥판 + 덮개. NVIDIA 공식 3D 모델 기준으로 설계됨 -> 케이스 STEP 좌표 = Jetson devkit STEP 좌표 (PCB 밑면 Z=0).
  덮개에 Ø37 팬 그릴, 옆면 통풍구, 뒤쪽 포트 구멍. 덮개는 M2.5 나사 4개로 옆벽 Ø2.5 구멍에 셀프 태핑.
드론용으로 바꾼 것:
  1. Jetson을 jet_rot = 0 (포트 오른쪽, 긴 변 앞뒤)으로 돌려 놓음 -> 뒤 프롭과 케이스 모서리 간격 확보.
  2. 원래 받침대 자리와 SSD 방열판 칸(보드 아래 19 mm)을 잘라 내고 2.5 mm 바닥을 새로 붙임.
     이 바닥이 Jetson 판을 대신함: 뒤쪽 암 나사 자리의 M2.5x30 스탠드오프 4개에 고정
     (케이스 안쪽 2개는 바닥 위에서 M2.5x8, 벽 밖 2개는 귀에서 M2.5x10).
  3. 원래 받침대 기둥(Ø6) 대신 Ø8 인서트 보스 + M2.5x5 스탠드오프 (보드 밑 부품 여유 약 4 mm).
  4. 두께 7 mm인 앞뒤 벽은 바깥 2.5 mm만 남기고 속을 비움 (덮개 나사 기둥은 그대로).
  5. 덮개를 jc_raise만큼 올림 (벽을 늘림): 팬 위 공기층 5.6 -> 12 mm (사양서 5.4 기준 10-15 mm).
  6. 앞벽에 40핀 헤더(UART) 케이블 구멍.
추가 구매 없이 (jc_hw_free = 1, 기본):
  - 금속 스탠드오프 대신 출력 기둥 4개 (M_JetsonPillar). 기둥 발을 원래 암 나사(M2.5x6)가 같이 조임.
    암 나사는 기둥 아래 옆 창으로 넣고, 2 mm 육각 렌치를 기둥 윗면(인서트 안쪽 -> Ø3 렌치 구멍)으로 넣어 조임.
    기둥 윗면 M3 인서트 -> 바닥에서 M3x8 (귀는 M3x10).
  - Jetson 보드: 바닥에 출력 받침 기둥 (Ø6), Dev Kit 받침대에서 뺀 원래 보드 나사 4개가 셀프 태핑.
    덮개 누름 기둥을 원본 길이로 되돌려 그 나사 머리를 누름.
  - 덮개: M3x10 4개를 벽 구멍 Ø2.7에 셀프 태핑.
Wi-Fi 안테나 2장: 케이스 왼쪽 안벽에 양면테이프로 붙임 (원래 자리 바닥에는 바닥 고정 볼트 머리가 옴).
출력: 바닥판은 바닥을 베드에, 덮개는 윗면을 베드에 (뒤집어서). 서포트 없음.
먼저 S500_Base, S500_Payload(jet_rot = 0)를 실행한 뒤 실행합니다. S500_JetsonPlate 대신 씁니다.
좌표/단위는 다른 스크립트와 같음 (+X 기수, +Y 좌측, +Z 위, mm).
"""

import adsk.core
import adsk.fusion
import traceback
import math
import os
import json
import datetime
import importlib.util

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
OUT_DIR = os.path.join(SCRIPT_DIR, 'output')
SCRIPTS = os.path.dirname(SCRIPT_DIR)
ROOT_NAME = 'S500_MOUNTS'
PART_PREFIXES = ('M_JetsonPlate', 'M_JetsonHardware', 'M_JetsonCase', 'M_JetsonPillar')
RESET_PARAMS = False
SHOW_MESSAGE = True
CASE_STEP = os.path.join(SCRIPTS, 'S500_Base', 'cad', 'jetson_case_makerworld_3445740', 'jetson_orin_nano_case.step')

# Holybro S500 상판 암 나사 중 뒤쪽 암 4개 자리 (우리 좌표) -> M2.5x30 스탠드오프
POSTS = ((-55.27, 34.06), (-55.27, -34.06), (-34.06, 55.27), (-34.06, -55.27))
# NVIDIA devkit STEP (파일 좌표, PCB 밑면 Z=0)
JET_HOLES = ((0, 0), (86, 0), (0, 58), (86, 58))
JET_HOLE_C = (43.0, 29.0)
# 원본 케이스 측정값 (파일 좌표, 044 측정)
CASE_OUT = (-13.25, -21.0, 105.25, 75.15)       # 바깥 X0, Y0, X1, Y1
CASE_IN = (-6.25, -17.3, 98.25, 72.75)          # 안쪽 (바닥 높이)
CASE_TOP = 35.47                                # 바닥판 벽 윗면 = 덮개 아랫면
CASE_LID_TOP = 37.47
CASE_POST_TOP = -4.90                           # 원래 받침대용 기둥 윗면
CASE_PEG_BOTTOM = 2.67                          # 덮개 누름 기둥 아랫면 (원래 보드 나사 머리 위)
CASE_FAN_GAP = 5.57                             # 원본 팬 위 공기층
LID_SCREWS = ((-9.8, -17.4), (-9.8, 71.5), (101.8, -17.4), (101.8, 71.5))
HDR_40 = (89.3, 3.5, 94.7, 54.5)                # 40핀 헤더 (X0, Y0, X1, Y1), 045/046 측정
STD_LEN = (3, 4, 5, 6, 8, 10, 12, 15, 18, 20, 25, 30, 35, 40)

PARAMS = [
    ('jcase_real', '1', '', '1이면 Jetson 케이스 사용 (S500_JetsonPlate 실행을 막음)'),
    ('jc_floor_t', '2.5 mm', 'mm', '케이스 바닥 두께, jp_t와 같아야 함 [설계값]'),
    ('jc_boss_d', '8 mm', 'mm', 'Jetson 인서트 보스 지름 [설계값]'),
    ('jc_boss_h', '4 mm', 'mm', '인서트 보스 높이, 바닥 윗면부터. 보스 + 스탠드오프 = jet_standoff [설계값]'),
    ('jc_ins_d', '3.6 mm', 'mm', 'M2.5 열압입 인서트 구멍 지름 [설계값]'),
    ('jc_ins_depth', '6 mm', 'mm', 'M2.5 인서트 구멍 깊이 [설계값]'),
    ('jc_skin', '2.5 mm', 'mm', '원본 7 mm 앞뒤 벽에서 남기는 바깥 두께 (속은 비움) [설계값]'),
    ('jc_pillar', '4.5 mm', 'mm', '덮개 나사 구멍 둘레로 속을 비우지 않는 반폭 [설계값]'),
    ('jc_raise', '6.5 mm', 'mm', '덮개를 올리는 높이: 팬 위 공기층 5.6 -> 12 mm (사양서 5.4) [설계값]'),
    ('jc_split_z', '22 mm', 'mm', '벽을 늘리는 높이, 파일 Z (덮개 나사 구멍 23.5보다 아래) [설계값]'),
    ('jc_ear_t', '4 mm', 'mm', '벽 밖 스탠드오프 귀 두께 [설계값]'),
    ('jc_pad_r', '6.5 mm', 'mm', '스탠드오프 귀 반지름 [설계값]'),
    ('jc_hole_d', '3.2 mm', 'mm', '바닥 고정 볼트 구멍 (M2.5, M3 둘 다 들어감) [설계값]'),
    ('jc_slot_w', '24 mm', 'mm', '앞벽 40핀 헤더 케이블 구멍 폭 [설계값]'),
    ('jc_slot_h', '8 mm', 'mm', '앞벽 케이블 구멍 높이 [설계값]'),
    ('jc_slot_z', '9 mm', 'mm', '케이블 구멍 아래끝, 파일 Z (보드 밑면 기준) [설계값]'),
    ('jc_hw_free', '1', '', '1이면 추가 구매 없이: 출력 기둥 + M3 인서트/볼트 + 원래 나사 재사용 (0이면 금속 스탠드오프 버전)'),
    ('jc_pil_d', '10 mm', 'mm', '출력 기둥 지름 (금속 스탠드오프 대신) [설계값]'),
    ('jc_pil_foot', '1.2 mm', 'mm', '기둥 발 두께: 원래 암 나사(M2.5x6)가 같이 조임 -> 나사산 물림 4.4 -> 3.2 mm [설계값]'),
    ('jc_pil_win_h', '10 mm', 'mm', '기둥 아래 옆 창 높이 (암 나사를 옆으로 넣고 L렌치로 조임) [설계값]'),
    ('jc_pil_win_w', '6 mm', 'mm', '기둥 아래 옆 창 폭 / 안쪽 지름 [설계값]'),
    ('jc_pil_key_d', '3 mm', 'mm', '기둥 가운데 렌치 구멍: 2 mm 육각 렌치를 위(인서트 안쪽)에서 넣어 암 나사를 조임 [설계값]'),
    ('jc_pil_ins_d', '4.2 mm', 'mm', '기둥 윗면 M3 열압입 인서트 구멍 지름 [일반값]'),
    ('jc_pil_ins_depth', '6 mm', 'mm', '기둥 윗면 M3 인서트 구멍 깊이 [일반값]'),
    ('jc_bolt_d', '3.4 mm', 'mm', 'M3 볼트 구멍 [사양서]'),
    ('jc_post_d', '6 mm', 'mm', 'Jetson 받침 기둥 지름 (출력, 원래 받침대 기둥과 같은 굵기) [설계값]'),
    ('jc_pilot_d', '2.2 mm', 'mm', 'Jetson 받침 기둥 나사 구멍 (Dev Kit 원래 보드 나사가 셀프 태핑) [설계값]'),
    ('jc_lid_pilot', '2.7 mm', 'mm', '덮개 나사 벽 구멍 (M3 셀프 태핑, 원본 Ø2.5) [설계값]'),
    ('m_jc_post', '1.6', '', '알루미늄 M2.5x30 스탠드오프 1개 g, jc_hw_free=0일 때 [추정]'),
    ('m_jc_m3', '0.9', '', 'M3 볼트 1개 g (길이 평균) [추정]'),
    ('m_jc_nut', '0.3', '', 'M3 너트 1개 g [추정]'),
    ('m_jc_js', '1.0', '', '황동 M2.5x5 스탠드오프 1개 g [추정]'),
    ('m_jc_screw', '0.5', '', 'M2.5 볼트 1개 g [추정]'),
    ('m_jc_insert', '0.35', '', 'M2.5 인서트 1개 g [추정]'),
]


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def opt(design, name, unit, default):
    p = design.userParameters.itemByName(name)
    if p is None:
        return default
    if unit == 'mm':
        return p.value * 10.0
    if unit == 'deg':
        return math.degrees(p.value)
    return p.value


def need(design, name, unit):
    p = design.userParameters.itemByName(name)
    if p is None:
        raise RuntimeError('매개변수 없음: ' + name)
    return opt(design, name, unit, None)


def load_own_params(design):
    ups = design.userParameters
    vals = {}
    for name, expr, unit, comment in PARAMS:
        p = ups.itemByName(name)
        if p is None:
            p = ups.add(name, adsk.core.ValueInput.createByString(expr), unit, comment)
        elif RESET_PARAMS:
            p.expression = expr
            p.comment = comment
        vals[name] = p.value * 10.0 if unit == 'mm' else p.value
    return vals


def child_by_comp(occ, name):
    occs = occ.childOccurrences if hasattr(occ, 'childOccurrences') else occ.occurrences
    for i in range(occs.count):
        if occs.item(i).component.name == name:
            return occs.item(i)
    return None


def bb_mm(bb):
    return (bb.minPoint.x * 10, bb.minPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.x * 10, bb.maxPoint.y * 10, bb.maxPoint.z * 10)


def occ_bb(occ):
    acc = None
    stack = [occ]
    while stack:
        o = stack.pop()
        for i in range(o.bRepBodies.count):
            try:
                q = bb_mm(o.bRepBodies.item(i).boundingBox)
            except Exception:
                continue
            acc = list(q) if acc is None else [min(acc[0], q[0]), min(acc[1], q[1]), min(acc[2], q[2]),
                                               max(acc[3], q[3]), max(acc[4], q[4]), max(acc[5], q[5])]
        for i in range(o.childOccurrences.count):
            stack.append(o.childOccurrences.item(i))
    return tuple(acc) if acc else None


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    B = None
    try:
        B = load_mod('S500_Base_lib', os.path.join(SCRIPTS, 'S500_Base', 'S500_Base.py'))
        B.OUT_DIR = OUT_DIR
        B.LOOKS.update({'petg_jcase': (235, 140, 45, None), 'petg_jlid': (250, 185, 95, None),
                        'alu': (178, 182, 190, None), 'brass': (205, 170, 75, None)})
        box, cyl, union, subtract, part = B.box, B.cyl, B.union, B.subtract, B.part
        tbm = B.tbm()
        INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType

        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
        for nm in ('S500_BASE', 'S500_PAYLOAD'):
            if nm not in occs:
                raise RuntimeError(nm + '가 없습니다. S500_Base, S500_Payload를 먼저 실행하세요.')
        if not os.path.exists(CASE_STEP):
            raise RuntimeError('케이스 STEP 없음: ' + CASE_STEP)
        base, pay = occs['S500_BASE'], occs['S500_PAYLOAD']
        mounts = occs.get(ROOT_NAME)
        if mounts is None:
            mounts = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            mounts.component.name = ROOT_NAME
        for i in reversed(range(mounts.childOccurrences.count)):
            o = mounts.childOccurrences.item(i)
            if o.component.name.startswith(PART_PREFIXES):
                o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()

        P = load_own_params(design)
        S = {'petg_density': opt(design, 'petg_density', '', 1.27), 'petg_fill': opt(design, 'petg_fill', '', 0.8)}
        notes = []
        jx = need(design, 'jet_x', 'mm')
        rot_deg = opt(design, 'jet_rot', 'deg', -90.0)
        if abs(rot_deg) > 0.1:
            notes.append('jet_rot = {:.0f}°: 케이스는 0° (포트 오른쪽) 기준으로 맞춰 확인함'.format(rot_deg))
        z0 = need(design, 'jp_z', 'mm')                 # 바닥 아랫면 = 스탠드오프 윗면
        t = need(design, 'jp_t', 'mm')
        js_total = need(design, 'jet_standoff', 'mm')   # 바닥 윗면 ~ PCB 밑면
        bat_x = need(design, 'bat_x', 'mm')
        m_bat = opt(design, 'm_bat', '', 499.0)
        if abs(t - P['jc_floor_t']) > 0.01:
            raise RuntimeError('jp_t({:.2f})와 jc_floor_t({:.2f})가 다릅니다'.format(t, P['jc_floor_t']))
        z1 = z0 + t
        z_pcb = z1 + js_total
        boss_top = z1 + P['jc_boss_h']
        js_len = z_pcb - boss_top
        if min(abs(js_len - s) for s in STD_LEN) > 0.1:
            notes.append('Jetson 스탠드오프 길이 {:.2f} mm가 표준이 아님'.format(js_len))
        dz = -B.CAD_FRAME_PLATE_MID_Y
        z_tp = B.CAD_FRAME_TP_TOP_Y + dz
        post_len = z0 - z_tp
        if min(abs(post_len - s) for s in STD_LEN) > 0.1:
            notes.append('프레임 스탠드오프 길이 {:.2f} mm가 표준이 아님'.format(post_len))

        rot = math.radians(rot_deg)
        cr, sr = round(math.cos(rot), 9), round(math.sin(rot), 9)
        o_j = (jx - (cr * JET_HOLE_C[0] - sr * JET_HOLE_C[1]), -(sr * JET_HOLE_C[0] + cr * JET_HOLE_C[1]))

        def jw(xf, yf):
            return (o_j[0] + cr * xf - sr * yf, o_j[1] + sr * xf + cr * yf)

        def jinv(X, Y):
            dx_, dy_ = X - o_j[0], Y - o_j[1]
            return (cr * dx_ + sr * dy_, -sr * dx_ + cr * dy_)

        def slab(x0, x1, y0, y1, za, zb):
            return box(((x0 + x1) / 2, (y0 + y1) / 2, (za + zb) / 2), (x1 - x0, y1 - y0, zb - za))
        BIG = 300.0

        # ---------------- 원본 케이스 (임시로 불러와 복사) ----------------
        tmp = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        tmp.component.name = 'CASE_TMP'
        try:
            opts = app.importManager.createSTEPImportOptions(CASE_STEP)
            opts.isViewFit = False
            app.importManager.importToTarget2(opts, tmp.component)
            src = [b for b in B.walk_bodies(tmp, []) if b.isSolid]
            src.sort(key=lambda b: -b.volume)
            if len(src) < 2:
                raise RuntimeError('케이스 STEP에서 바디 2개(바닥판, 덮개)를 찾지 못함')
            orig = {'tray_cm3': round(src[0].volume, 2), 'lid_cm3': round(src[1].volume, 2)}
            tray = tbm.copy(src[0])
            lid = tbm.copy(src[1])
        finally:
            tmp.deleteMe()

        # ---------------- 바닥판 고치기 (파일 좌표, PCB 밑면 Z=0) ----------------
        d = P['jc_raise']
        zs = P['jc_split_z']

        def cut_z(body, za, zb):
            c = tbm.copy(body)
            tbm.booleanOperation(c, slab(-BIG, BIG, -BIG, BIG, za, zb), INTER)
            return c
        if d > 0.01:
            lower = cut_z(tray, -BIG, zs)
            upper = cut_z(tray, zs, BIG)
            band = cut_z(tray, zs - d, zs)
            mv = adsk.core.Matrix3D.create()
            mv.translation = adsk.core.Vector3D.create(0, 0, d / 10.0)
            tbm.transform(upper, mv)
            tbm.transform(band, mv)
            tray = lower
            union(tray, band)
            union(tray, upper)
            tbm.transform(lid, mv)
        zf0, zf1 = z0 - z_pcb, z1 - z_pcb                     # 바닥 아랫면/윗면 (파일 Z)
        tbm.booleanOperation(tray, slab(-BIG, BIG, -BIG, BIG, zf0, BIG), INTER)
        for hx, hy in JET_HOLES:                               # 원래 받침대용 기둥 제거
            subtract(tray, cyl((hx, hy, zf0 - 1), (hx, hy, CASE_POST_TOP + 0.3), 3.4))
        top_z = CASE_TOP + d
        ys0, ys1 = LID_SCREWS[0][1] + P['jc_pillar'], LID_SCREWS[1][1] - P['jc_pillar']
        for xa, xb in ((CASE_OUT[0] + P['jc_skin'], CASE_IN[0] + 0.02), (CASE_IN[2] - 0.02, CASE_OUT[2] - P['jc_skin'])):
            subtract(tray, slab(xa, xb, ys0, ys1, zf1, top_z + 1))   # 두꺼운 앞뒤 벽 속 비우기
        union(tray, slab(CASE_OUT[0], CASE_OUT[2], CASE_OUT[1], CASE_OUT[3], zf0, zf1))   # 새 바닥
        hw_free = P['jc_hw_free'] >= 0.5
        bt = zf1 + P['jc_boss_h']
        if hw_free:
            # Jetson 받침 기둥 (출력, 보드 밑면까지) + Dev Kit 원래 보드 나사가 셀프 태핑하는 구멍
            for hx, hy in JET_HOLES:
                union(tray, cyl((hx, hy, zf1 - 0.3), (hx, hy, 0.0), P['jc_post_d'] / 2))
            for hx, hy in JET_HOLES:
                subtract(tray, cyl((hx, hy, -7.0), (hx, hy, 0.5), P['jc_pilot_d'] / 2))
        else:
            for hx, hy in JET_HOLES:
                union(tray, cyl((hx, hy, zf1 - 0.3), (hx, hy, bt), P['jc_boss_d'] / 2))
            for hx, hy in JET_HOLES:
                subtract(tray, cyl((hx, hy, bt - P['jc_ins_depth']), (hx, hy, bt + 1), P['jc_ins_d'] / 2))
        # 프레임 스탠드오프 자리: 케이스 안이면 바닥 구멍, 벽 밖이면 귀
        ear_t, pr = P['jc_ear_t'], P['jc_pad_r']
        posts_f = [jinv(px, py) for px, py in POSTS]
        kinds = []
        for fx, fy in posts_f:
            inside = (CASE_IN[0] + 3 < fx < CASE_IN[2] - 3) and (CASE_IN[1] + 3 < fy < CASE_IN[3] - 3)
            outside = not (CASE_OUT[0] - pr < fx < CASE_OUT[2] + pr and CASE_OUT[1] - pr < fy < CASE_OUT[3] + pr) or \
                fx < CASE_OUT[0] - 1 or fx > CASE_OUT[2] + 1 or fy < CASE_OUT[1] - 1 or fy > CASE_OUT[3] + 1
            if inside:
                kinds.append('floor')
                continue
            if not outside:
                notes.append('스탠드오프 ({:.1f}, {:.1f})가 케이스 벽 안에 걸림'.format(fx, fy))
            ear = cyl((fx, fy, zf0), (fx, fy, zf0 + ear_t), pr)
            if fy > CASE_OUT[3] - 1:
                union(ear, slab(fx - pr, fx + pr, CASE_OUT[3] - 2, fy, zf0, zf0 + ear_t))
            elif fy < CASE_OUT[1] + 1:
                union(ear, slab(fx - pr, fx + pr, fy, CASE_OUT[1] + 2, zf0, zf0 + ear_t))
            if fx > CASE_OUT[2] - 1:
                union(ear, slab(CASE_OUT[2] - 2, fx, fy - pr, fy + pr, zf0, zf0 + ear_t))
            elif fx < CASE_OUT[0] + 1:
                union(ear, slab(fx, CASE_OUT[0] + 2, fy - pr, fy + pr, zf0, zf0 + ear_t))
            union(tray, ear)
            kinds.append('ear')
        hole_d = P['jc_bolt_d'] if hw_free else P['jc_hole_d']
        for fx, fy in posts_f:
            subtract(tray, cyl((fx, fy, zf0 - 1), (fx, fy, zf0 + ear_t + 1), hole_d / 2))
        # 앞벽 40핀 헤더 케이블 구멍
        yc = (HDR_40[1] + HDR_40[3]) / 2
        sw, sh, sz = P['jc_slot_w'], P['jc_slot_h'], P['jc_slot_z']
        subtract(tray, slab(CASE_IN[2] - 1, CASE_OUT[2] + 1, yc - sw / 2, yc + sw / 2, sz, sz + sh))
        peg_bottom = CASE_PEG_BOTTOM + d
        if hw_free:
            # 덮개 나사: M3 셀프 태핑 (벽 구멍 Ø2.5 -> Ø2.7)
            for lx, ly in LID_SCREWS:
                subtract(tray, cyl((lx, ly, CASE_TOP + d - 12), (lx, ly, CASE_TOP + d + 1), P['jc_lid_pilot'] / 2))
            # 덮개 누름 기둥을 원본 길이로: Dev Kit 원래 보드 나사 머리를 눌러 보드가 들리지 않게
            for hx, hy in JET_HOLES:
                union(lid, cyl((hx, hy, CASE_PEG_BOTTOM), (hx, hy, CASE_PEG_BOTTOM + d + 0.5), 2.5))
            peg_bottom = CASE_PEG_BOTTOM
        elif peg_bottom < 1.6 + 2.5 + 0.4:
            subtract(lid, slab(-BIG, BIG, -BIG, BIG, -BIG, 1.6 + 2.5 + 0.4))
            notes.append('덮개 누름 기둥을 M2.5 나사 머리 위로 잘라냄')

        # ---------------- 세계 좌표로 ----------------
        Mj = adsk.core.Matrix3D.create()
        Mj.setWithCoordinateSystem(B.pt(o_j[0], o_j[1], z_pcb), B.vec(cr, sr, 0), B.vec(-sr, cr, 0), B.vec(0, 0, 1))
        tbm.transform(tray, Mj)
        tbm.transform(lid, Mj)

        # ---------------- 하드웨어 ----------------
        af = 5.0

        def hexp(cx, cy, za, zb):
            h = None
            for ang in (0.0, 60.0, 120.0):
                a = math.radians(ang)
                s_ = box((cx, cy, (za + zb) / 2), (af, af * 3, zb - za), (math.cos(a), math.sin(a), 0), (-math.sin(a), math.cos(a), 0))
                if h is None:
                    h = s_
                else:
                    tbm.booleanOperation(h, s_, INTER)
            return h

        holes_w = [jw(hx, hy) for hx, hy in JET_HOLES]
        hw = []
        pillars = []
        screw_spec = []
        if hw_free:
            # 출력 기둥: 발(암 나사가 같이 조임) + 아래 옆 창(암 나사를 넣고 L렌치로 조임) + 윗면 M3 인서트
            pd, foot = P['jc_pil_d'], P['jc_pil_foot']
            wh, ww = P['jc_pil_win_h'], P['jc_pil_win_w']
            for i, (px, py) in enumerate(POSTS):
                b_ = cyl((px, py, z_tp), (px, py, z0), pd / 2)
                subtract(b_, cyl((px, py, z_tp - 1), (px, py, z_tp + foot + 0.1), 1.4))
                subtract(b_, cyl((px, py, z_tp + foot), (px, py, z_tp + foot + wh), ww / 2))
                ln = math.hypot(px, py)
                ux, uy = px / ln, py / ln                       # 기체 바깥쪽으로 창을 냄
                subtract(b_, box((px + ux * (pd / 4 + 0.25), py + uy * (pd / 4 + 0.25), z_tp + foot + wh / 2),
                                 (pd / 2 + 1.5, ww, wh), (ux, uy, 0), (-uy, ux, 0)))
                subtract(b_, cyl((px, py, z0 - P['jc_pil_ins_depth']), (px, py, z0 + 1), P['jc_pil_ins_d'] / 2))
                # 렌치 구멍: 인서트 아래에서 옆 창 공간까지 (2 mm 육각 렌치를 위에서 넣어 암 나사를 조임)
                subtract(b_, cyl((px, py, z_tp + foot + wh - 0.5), (px, py, z0 - P['jc_pil_ins_depth'] + 0.5), P['jc_pil_key_d'] / 2))
                pillars.append(part('JetsonPillar_{}'.format(i + 1), b_, 'petg_jcase', 'm_M_JetsonPillar', 1.0))
                # 원래 암 나사 (M2.5x6): 기둥 발 위에서 조임
                zs_ = z_tp + foot
                a_ = cyl((px, py, zs_), (px, py, zs_ + 2.5), 2.25)
                union(a_, cyl((px, py, zs_ - 6), (px, py, zs_ + 0.5), 1.2))
                hw.append(part('ArmScrew_M2.5x6_orig_{}'.format(i + 1), a_, 'screw', 'jc_armscrew', 0.4))
                # 기둥 윗면 M3 인서트
                c_ = cyl((px, py, z0 - P['jc_pil_ins_depth']), (px, py, z0), P['jc_pil_ins_d'] / 2)
                subtract(c_, cyl((px, py, z0 - P['jc_pil_ins_depth'] - 1), (px, py, z0 + 1), 1.5))
                hw.append(part('Insert_M3_{}'.format(i + 1), c_, 'brass', 'jc_insert', 0.5))
            for i, ((px, py), kind) in enumerate(zip(POSTS, kinds)):
                zh = z1 if kind == 'floor' else z0 + ear_t
                L = 8 if kind == 'floor' else 10
                b_ = cyl((px, py, zh), (px, py, zh + 3.0), 2.75)
                union(b_, cyl((px, py, zh - L), (px, py, zh + 0.5), 1.4))
                hw.append(part('FloorBolt_M3x{}_{}'.format(L, i + 1), b_, 'screw', 'jc_m3', P['m_jc_m3']))
                screw_spec.append({'xy': [px, py], 'kind': kind, 'screw': 'M3x{}'.format(L), 'thread_in_insert_mm': round(L - (zh - z0), 1)})
        else:
            for i, (px, py) in enumerate(POSTS):
                b_ = hexp(px, py, z_tp, z0)
                subtract(b_, cyl((px, py, z0 - 6), (px, py, z0 + 1), 1.25))
                union(b_, cyl((px, py, z_tp - 6), (px, py, z_tp + 0.5), 1.2))
                hw.append(part('Post_M2.5x{:.0f}_{}'.format(post_len, i + 1), b_, 'alu', 'jc_post', P['m_jc_post']))
            for i, ((px, py), kind) in enumerate(zip(POSTS, kinds)):
                zh = z1 if kind == 'floor' else z0 + ear_t
                L = 8 if kind == 'floor' else 10
                b_ = cyl((px, py, zh), (px, py, zh + 2.5), 2.25)
                union(b_, cyl((px, py, zh - L), (px, py, zh + 0.5), 1.2))
                hw.append(part('PlateScrew_M2.5x{}_{}'.format(L, i + 1), b_, 'screw', 'jc_screw', P['m_jc_screw']))
                screw_spec.append({'xy': [px, py], 'kind': kind, 'screw': 'M2.5x{}'.format(L), 'thread_in_post_mm': round(L - (zh - z0), 1)})
            for i, (hx, hy) in enumerate(holes_w):
                b_ = cyl((hx, hy, boss_top - P['jc_ins_depth']), (hx, hy, boss_top), P['jc_ins_d'] / 2)
                subtract(b_, cyl((hx, hy, boss_top - P['jc_ins_depth'] - 1), (hx, hy, boss_top + 1), 1.25))
                hw.append(part('Insert_M2.5_{}'.format(i + 1), b_, 'brass', 'jc_insert', P['m_jc_insert']))
            for i, (hx, hy) in enumerate(holes_w):
                b_ = hexp(hx, hy, boss_top, z_pcb)
                subtract(b_, cyl((hx, hy, z_pcb - min(4.0, js_len - 0.5)), (hx, hy, z_pcb + 1), 1.25))
                union(b_, cyl((hx, hy, boss_top - 5), (hx, hy, boss_top + 0.5), 1.2))
                hw.append(part('JetsonStandoff_M2.5x{:.0f}_{}'.format(js_len, i + 1), b_, 'brass', 'jc_js', P['m_jc_js']))
        z_lid = z_pcb + CASE_LID_TOP + d
        for i, (lx, ly) in enumerate(LID_SCREWS):
            wx, wy = jw(lx, ly)
            if hw_free:
                b_ = cyl((wx, wy, z_lid), (wx, wy, z_lid + 3.0), 2.75)
                union(b_, cyl((wx, wy, z_lid - 10), (wx, wy, z_lid + 0.5), 1.35))
                hw.append(part('LidScrew_M3x10_{}'.format(i + 1), b_, 'screw', 'jc_m3', P['m_jc_m3']))
            else:
                b_ = cyl((wx, wy, z_lid), (wx, wy, z_lid + 2.5), 2.25)
                union(b_, cyl((wx, wy, z_lid - 10), (wx, wy, z_lid + 0.5), 1.2))
                hw.append(part('LidScrew_M2.5x10_{}'.format(i + 1), b_, 'screw', 'jc_screw', P['m_jc_screw']))

        # ---------------- Fusion에 추가 ----------------
        dens = S['petg_density'] * S['petg_fill']
        made = {}
        for cname, body, look in (('M_JetsonCaseTray', tray, 'petg_jcase'), ('M_JetsonCaseLid', lid, 'petg_jlid')):
            mass = body.volume * dens
            occ_px, items = B.add_dummy_component(design, mounts, cname, [part(cname[2:], body, look, 'm_' + cname, mass)])
            b = items[0][0]
            B.apply_group_mass(app, design, 'm_' + cname, [b], mass)
            B.set_look(app, design, b, look)
            made[cname] = {'body': b, 'occ': occ_px}
        pil_items = []
        if pillars:
            for pp_ in pillars:
                pp_['mass'] = pp_['body'].volume * dens
            occ_pl, pil_items = B.add_dummy_component(design, mounts, 'M_JetsonPillar', pillars)
            B.apply_group_mass(app, design, 'm_M_JetsonPillar', [b for b, _ in pil_items], sum(pp_['mass'] for pp_ in pillars))
            for b, _ in pil_items:
                B.set_look(app, design, b, 'petg_jcase')
            made['M_JetsonPillar'] = {'body': pil_items[0][0], 'occ': occ_pl}
        occ_h, items_h = B.add_dummy_component(design, mounts, 'M_JetsonHardware', hw)
        groups = {}
        for b, pp in items_h:
            groups.setdefault(pp['mkey'], []).append((b, pp))
        for key, lst in groups.items():
            B.apply_group_mass(app, design, key, [x[0] for x in lst], sum(x[1]['mass'] for x in lst))
            for b, pp in lst:
                B.set_look(app, design, b, pp['look'])
        adsk.doEvents()
        parts_info = {}
        for cname, v in made.items():
            b = v['body']
            bb = b.boundingBox
            parts_info[cname] = {'mass_g': round(b.physicalProperties.mass * 1000, 1), 'volume_cm3': round(b.volume, 2),
                                 'size_mm': [round((bb.maxPoint.x - bb.minPoint.x) * 10, 1), round((bb.maxPoint.y - bb.minPoint.y) * 10, 1),
                                             round((bb.maxPoint.z - bb.minPoint.z) * 10, 1)],
                                 'bb_mm': [round(q, 1) for q in bb_mm(bb)]}
        if pil_items:
            parts_info['M_JetsonPillar']['mass_g'] = round(sum(b.physicalProperties.mass for b, _ in pil_items) * 1000, 1)
            parts_info['M_JetsonPillar']['count'] = len(pil_items)
        hw_mass = sum(b.physicalProperties.mass for b, _ in items_h) * 1000
        my_bodies = [made['M_JetsonCaseTray']['body'], made['M_JetsonCaseLid']['body']] + [b for b, _ in pil_items] + [b for b, _ in items_h]
        my_names = ['JetsonCaseTray', 'JetsonCaseLid'] + [pp['name'] for _, pp in pil_items] + [pp['name'] for _, pp in items_h]
        my_boxes = [bb_mm(b.boundingBox) for b in my_bodies]

        # ---------------- 바꿔 끼우는 암 나사 숨기기 ----------------
        replaced = []
        frame = child_by_comp(base, 'B_Frame_CAD')
        if frame is not None and frame.childOccurrences.count:
            asm = frame.childOccurrences.item(0)
            for i in range(asm.childOccurrences.count):
                arm = asm.childOccurrences.item(i)
                if not arm.name.upper().startswith('ARM-S500'):
                    continue
                for j in range(arm.childOccurrences.count):
                    c = arm.childOccurrences.item(j)
                    if not c.name.upper().startswith('GB70'):
                        continue
                    q = occ_bb(c)
                    if q is None:
                        continue
                    cx, cy = (q[0] + q[3]) / 2, (q[1] + q[4]) / 2
                    if q[5] > z_tp and any(math.hypot(cx - px, cy - py) < 1.0 for px, py in POSTS):
                        c.isLightBulbOn = False
                        replaced.append(c.name)
        if len(replaced) != len(POSTS):
            notes.append('바꿔 끼울 암 나사 {}개만 찾음'.format(len(replaced)))

        # ---------------- 간섭 ----------------
        def overlaps(q, r, m=0.5):
            return (q[0] < r[3] + m and q[3] > r[0] - m and q[1] < r[4] + m and q[4] > r[1] - m
                    and q[2] < r[5] + m and q[5] > r[2] - m)
        jet = child_by_comp(pay, 'P_Jetson')
        jet_bb, jet_checked, jet_hits = None, 0, []
        if jet is not None:
            jet_bb = occ_bb(jet)
            for b in B.walk_bodies(jet, []):
                try:
                    if not b.isSolid:
                        continue
                    q = bb_mm(b.boundingBox)
                except Exception:
                    continue
                near = [k for k, r in enumerate(my_boxes) if overlaps(q, r)]
                if not near:
                    continue
                jet_checked += 1
                path = b.assemblyContext.fullPathName if b.assemblyContext else b.parentComponent.name
                for k in near:
                    try:
                        ca = tbm.copy(b)
                        tbm.booleanOperation(ca, tbm.copy(my_bodies[k]), INTER)
                        v = ca.volume * 1000.0
                    except Exception:
                        v = 0.0
                        B.log('Jetson 교집합 계산 실패: ' + path)
                    if v > 0.05:
                        jet_hits.append((my_names[k], path.split('+', 2)[-1] + '/' + b.name, round(v, 1)))
        ents = []
        for nm in ('S500_BASE', 'S500_PAYLOAD', 'S500_FOV'):
            o = occs.get(nm)
            if o:
                for i in range(o.childOccurrences.count):
                    c = o.childOccurrences.item(i)
                    if c.component.name != 'P_Jetson':
                        ents.append(c)
        for i in range(mounts.childOccurrences.count):
            c = mounts.childOccurrences.item(i)
            if not c.component.name.startswith(PART_PREFIXES):
                ents.append(c)
        ents += my_bodies
        raw = B.check_interference(design, ents, B.entity_label)
        physical, fov_block, expected, errs = [], [], [], []
        for me, other, v in jet_hits:
            up = other.upper()
            if 'WIFI_ANT' in up or 'P3526' in up or 'COAXIAL' in up:
                expected.append(me + ' <-> Wi-Fi 안테나/동축선 원래 자리 (안테나는 케이스 왼쪽 안벽으로 옮겨 붙임) {:.1f} mm3'.format(v))
            elif '155-0900' in up and (me.startswith('JetsonStandoff') or me.startswith('Insert') or me == 'JetsonCaseTray'):
                expected.append(me + ' <-> 원래 보드 고정 나사 자리 (같은 자리에 새 스탠드오프) {:.1f} mm3'.format(v))
            elif 'WIRE_FAN' in up and v < 30:
                expected.append(me + ' <-> 팬 전선 모델 (실물은 휘어서 정리) {:.1f} mm3'.format(v))
            else:
                physical.append({'part': me, 'with': 'P_Jetson/' + other, 'volume_mm3': v})
        for r_ in raw:
            if 'error' in r_:
                errs.append(r_['error'])
                continue
            a, b_ = r_['a'], r_['b']
            ina = [n for n in my_names if a.endswith('/' + n)]
            inb = [n for n in my_names if b_.endswith('/' + n)]
            if not ina and not inb:
                continue
            if ina and inb:
                me, other = ina[0], 'M_Jetson/' + inb[0]
            else:
                me = (ina or inb)[0]
                other = b_ if ina else a
            if any((rn + '/') in other or (rn + '+') in other for rn in replaced):
                expected.append(me + ' <-> 교체한 암 나사 자리')
            elif me.startswith('Post_') and ('ARM-S500' in other or 'S500-JIBI' in other) and r_['volume_mm3'] < 40:
                expected.append(me + ' 수나사 <-> 암 나사 구멍')
            elif me.startswith('ArmScrew') and ('ARM-S500' in other or 'S500-JIBI' in other or 'TOP-PLATE' in other.upper()) and r_['volume_mm3'] < 40:
                expected.append(me + ' <-> 암 나사 구멍 (원래 나사를 그대로 씀)')
            elif (('LidScrew' in me and 'JetsonCaseTray' in other) or (me == 'JetsonCaseTray' and 'LidScrew' in other)) and r_['volume_mm3'] < 5:
                expected.append('덮개 나사 <-> 벽 나사 구멍 Ø2.5 (셀프 태핑 자리)')
            elif 'KeepOut_JetsonEnvelope' in other and (me.startswith('JetsonStandoff') or me in ('JetsonCaseTray', 'JetsonCaseLid')):
                expected.append(me + ' <-> Jetson 외곽 상자 (상자 근사, 실제 형상은 따로 검사)')
            elif 'S500_FOV' in other:
                fov_block.append({'part': me, 'with': other.split('/')[-1], 'volume_mm3': r_['volume_mm3']})
            else:
                physical.append({'part': me, 'with': other, 'volume_mm3': r_['volume_mm3']})
        expected = sorted(set(expected))

        # ---------------- 여유 치수 ----------------
        clear = {'frame_standoff_len_mm': round(post_len, 2), 'jetson_standoff_len_mm': round(js_len, 2),
                 'fan_air_gap_mm': round(CASE_FAN_GAP + d, 2), 'lid_peg_above_pcb_mm': round(peg_bottom - 1.6, 2)}
        fc = child_by_comp(base, 'B_FC_Pixhawk6C')
        q = occ_bb(fc) if fc is not None else None
        if q:
            clear['pixhawk_top_to_floor_bottom'] = round(z0 - q[5], 2)
        pwm_top = None
        for i in range(base.childOccurrences.count):
            c = base.childOccurrences.item(i)
            if c.component.name.startswith('B_PWM'):
                qq = occ_bb(c)
                if qq:
                    pwm_top = qq[5] if pwm_top is None else max(pwm_top, qq[5])
        if pwm_top is not None:
            clear['pwm_adapter_top_to_floor_bottom'] = round(z0 - pwm_top, 2)
        case_bb = None
        for k in (0, 1):
            qq = my_boxes[k]
            case_bb = list(qq) if case_bb is None else [min(case_bb[0], qq[0]), min(case_bb[1], qq[1]), min(case_bb[2], qq[2]),
                                                        max(case_bb[3], qq[3]), max(case_bb[4], qq[4]), max(case_bb[5], qq[5])]
        clear['case_bb_mm'] = [round(v, 1) for v in case_bb]
        gps = child_by_comp(base, 'B_GPS_M10')
        if gps is not None and occ_bb(gps):
            g = occ_bb(gps)
            clear['gps_bottom_minus_lid_top'] = round(g[2] - case_bb[5], 2)
            clear['gps_front_gap_x'] = round(g[0] - case_bb[3], 1)
        props = child_by_comp(base, 'B_PropDiscs')
        mmgr = app.measureManager
        if props is not None:
            best = {}
            for pb in B.walk_bodies(props, []):
                for k, nm in ((0, 'tray'), (1, 'lid')):
                    try:
                        dist = mmgr.measureMinimumDistance(pb, my_bodies[k]).value * 10.0
                    except Exception:
                        continue
                    if nm not in best or dist < best[nm][0]:
                        best[nm] = (dist, pb.name)
            clear['prop_disc_to_case_mm'] = {k: [round(v[0], 1), v[1]] for k, v in best.items()}

        # ---------------- STL ----------------
        stl_dir = os.path.join(OUT_DIR, 'stl')
        os.makedirs(stl_dir, exist_ok=True)
        for fn in os.listdir(stl_dir):
            try:
                os.remove(os.path.join(stl_dir, fn))
            except Exception:
                pass
        stl_files = []
        em = design.exportManager
        for cname in [c for c in ('M_JetsonCaseTray', 'M_JetsonCaseLid', 'M_JetsonPillar') if c in made]:
            try:
                fname = cname + '.stl'
                o_ = em.createSTLExportOptions(made[cname]['body'], os.path.join(stl_dir, fname))
                o_.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
                em.execute(o_)
                stl_files.append(fname)
            except Exception:
                B.log('STL 내보내기 실패: ' + cname)

        # ---------------- 전체 질량/CG ----------------
        tm = mx_ = my_ = mz_ = 0.0
        for o in (base, pay, mounts):
            pp = o.physicalProperties
            m = pp.mass * 1000
            c = pp.centerOfMass
            tm += m
            mx_ += m * c.x * 10
            my_ += m * c.y * 10
            mz_ += m * c.z * 10
        cg = [mx_ / tm, my_ / tm, mz_ / tm]
        bat_x_zero = bat_x - tm * cg[0] / m_bat
        bat_l = need(design, 'bat_l', 'mm')
        stop = opt(design, 'rmc_stop_x', 'mm', -112.0)

        # ---------------- 화면 ----------------
        vp = app.activeViewport
        try:
            vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
        except Exception:
            pass

        def shot(name, tgt, dvec, ext, up=(0, 0, 1)):
            for _ in range(2):
                cam = vp.camera
                cam.isSmoothTransition = False
                cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
                t_ = adsk.core.Point3D.create(tgt[0] / 10, tgt[1] / 10, tgt[2] / 10)
                v = adsk.core.Vector3D.create(*dvec)
                v.normalize()
                v.scaleBy(120.0)
                cam.target = t_
                cam.eye = adsk.core.Point3D.create(t_.x + v.x, t_.y + v.y, t_.z + v.z)
                cam.upVector = adsk.core.Vector3D.create(*up)
                cam.isFitView = False
                cam.viewExtents = ext
                vp.camera = cam
                adsk.doEvents()
                vp.refresh()
            p_ = os.path.join(OUT_DIR, name + '.png')
            vp.saveAsImageFile(p_, 1600, 1200)
            return os.path.basename(p_)

        shots = []
        state = {}
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            state[o.component.name] = o.isLightBulbOn
        fov = occs.get('S500_FOV')
        cx_, cy_ = (case_bb[0] + case_bb[3]) / 2, (case_bb[1] + case_bb[4]) / 2
        hidden = []
        try:
            if fov:
                fov.isLightBulbOn = False
            shots.append(shot('jcase_installed_iso', (cx_, cy_, 55), (1, -1.15, 0.85), 32))
            shots.append(shot('jcase_installed_side', (cx_, 0, 50), (0.02, -1, 0.03), 28))
            lid_occ = made['M_JetsonCaseLid']['occ']
            lid_occ.isLightBulbOn = False
            hidden.append(lid_occ)
            shots.append(shot('jcase_open_iso', (cx_, cy_, 60), (-0.9, -1.0, 1.1), 22))
            pay.isLightBulbOn = False
            shots.append(shot('jcase_tray_iso', (cx_, cy_, 55), (1, 1.1, 0.9), 22))
            lid_occ.isLightBulbOn = True
            hidden.remove(lid_occ)
            base.isLightBulbOn = False
            for i in range(mounts.childOccurrences.count):
                c = mounts.childOccurrences.item(i)
                if not c.component.name.startswith(PART_PREFIXES) and c.isLightBulbOn:
                    c.isLightBulbOn = False
                    hidden.append(c)
            shots.append(shot('jcase_parts_bottom', (cx_, cy_, 55), (0.6, -0.7, -1), 20))
        finally:
            for c in hidden:
                c.isLightBulbOn = True
            for i in range(root.occurrences.count):
                o = root.occurrences.item(i)
                if o.component.name in state:
                    o.isLightBulbOn = state[o.component.name]
            try:
                vp.fit()
            except Exception:
                pass

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'source': {'model': 'MakerWorld 3445740 Jetson Orin Nano case for M.2 SSD with heatsink', 'license': 'CC BY-NC-SA 4.0',
                       'file': os.path.basename(CASE_STEP), 'original_volume_cm3': orig},
            'jet_rot_deg': round(rot_deg, 1), 'jet_x': round(jx, 1),
            'parts': parts_info,
            'hardware_mass_g': round(hw_mass, 1),
            'total_case_mass_g': round(sum(v['mass_g'] for v in parts_info.values()) + hw_mass, 1),
            'levels_mm': {'top_plate_top': round(z_tp, 2), 'floor_bottom': round(z0, 2), 'floor_top': round(z1, 2),
                          'boss_top': round(boss_top, 2), 'jetson_pcb_bottom': round(z_pcb, 2),
                          'lid_top': round(z_pcb + CASE_LID_TOP + d, 2)},
            'posts': [{'world': list(p_), 'file': [round(v, 2) for v in f_], 'kind': k} for p_, f_, k in zip(POSTS, posts_f, kinds)],
            'plate_screws': screw_spec,
            'jetson_holes_world': [[round(v, 2) for v in h] for h in holes_w],
            'replaced_arm_screws': replaced,
            'clearances_mm': clear,
            'hardware': ({'frame_pillar': '출력 기둥 x4 (Ø{:.0f} x {:.0f}, 발 {:.1f} mm). 원래 암 나사 M2.5x6이 발을 같이 조임 (나사산 물림 약 {:.1f} mm)'.format(
                              P['jc_pil_d'], post_len, P['jc_pil_foot'], 6 - 1.62 - P['jc_pil_foot']),
                          'floor_screws': ', '.join(sorted(set('{} x{}'.format(s['screw'], sum(1 for q_ in screw_spec if q_['screw'] == s['screw'])) for s in screw_spec))) + ' -> 기둥 윗면 M3 인서트 x4',
                          'jetson_screw': 'Dev Kit 받침대에서 뺀 원래 보드 나사 x4 -> 출력 받침 기둥 Ø{:.1f} 구멍 (셀프 태핑). 덮개 누름 기둥이 나사 머리를 누름'.format(P['jc_pilot_d']),
                          'lid_screw': 'M3x10 x4 (덮개 2 mm + 벽 구멍 Ø{:.1f}에 셀프 태핑 8 mm)'.format(P['jc_lid_pilot'])} if hw_free else
                         {'frame_standoff': 'M2.5x{:.0f} 육각 수-암 x4 (뒤쪽 암 나사 자리)'.format(post_len),
                          'floor_screws': ', '.join(sorted(set('{} x{}'.format(s['screw'], sum(1 for q_ in screw_spec if q_['screw'] == s['screw'])) for s in screw_spec))),
                          'insert': 'M2.5 열압입 인서트 x4 (Ø{:.1f} x {:.0f})'.format(P['jc_ins_d'], P['jc_ins_depth']),
                          'jetson_standoff': 'M2.5x{:.0f} 육각 수-암 x4'.format(js_len),
                          'jetson_screw': 'M2.5x5 x4 (PCB 1.6 + 나사산 3.4)',
                          'lid_screw': 'M2.5x10 x4 (덮개 2 mm + 벽 구멍 8 mm, 셀프 태핑)'}),
            'total_with_mounts': {'mass_g': round(tm, 1), 'cg_mm': [round(v, 2) for v in cg]},
            'battery': {'bat_x_now': round(bat_x, 1), 'bat_x_for_cg_x_zero': round(bat_x_zero, 1),
                        'spacer_for_cg_zero_mm': round((bat_x_zero - bat_l / 2) - stop, 1)},
            'jetson_bodies_checked': jet_checked,
            'wifi_antenna': 'Dev Kit 받침대에 붙어 있던 Wi-Fi 안테나 2장(11x48)은 케이스 왼쪽 안벽에 양면테이프로 붙임',
            'physical_interference': physical,
            'fov_blocked': fov_block,
            'expected_contacts': expected,
            'interference_errors': errs,
            'notes': notes,
            'stl': stl_files,
            'screenshots': shots,
            'log': B._log,
        }
        with open(os.path.join(OUT_DIR, 'report.json'), 'w', encoding='utf-8') as fh:
            json.dump(report, fh, ensure_ascii=False, indent=2)
        err = os.path.join(OUT_DIR, 'error.txt')
        if os.path.exists(err):
            os.remove(err)
        print(json.dumps({'parts': {k: (v['mass_g'], v['size_mm']) for k, v in parts_info.items()}, 'hw_g': round(hw_mass, 1),
                          'physical': physical, 'fov_block': fov_block, 'n_expected': len(expected), 'errs': errs,
                          'clear': clear, 'total': report['total_with_mounts'], 'battery': report['battery'],
                          'kinds': kinds, 'replaced': len(replaced), 'notes': notes, 'jet_checked': jet_checked}, ensure_ascii=False))
        if SHOW_MESSAGE:
            ui.messageBox('Jetson 케이스 생성 완료\n바닥판 {} g, 덮개 {} g, 하드웨어 {:.0f} g\n물리 간섭 {}건\n결과: {}'.format(
                parts_info['M_JetsonCaseTray']['mass_g'], parts_info['M_JetsonCaseLid']['mass_g'], hw_mass, len(physical), OUT_DIR),
                'S500_JetsonCase')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_JetsonCase')
        if not SHOW_MESSAGE:
            raise
