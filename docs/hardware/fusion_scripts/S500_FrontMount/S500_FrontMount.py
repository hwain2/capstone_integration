# -*- coding: utf-8 -*-
"""
S500 앞쪽 듀얼 마운트 (사양서 8장 5단계 첫 번째 부품) - PETG 3D 프린팅, M3 열압입 인서트

구성 (S500_MOUNTS 아래 컴포넌트 하나 = 부품 하나):
  M_FrontPlate : 판 + 봉 받침(아래 반쪽 클램프) + 보강 리브. 판 밑면이 프린터 베드 쪽.
                 배터리가 밀려 들어오는 자리(가운데 홈)는 비워 둠.
                 A8 mini 구멍 4개, 라이다 짐벌(GIMB-2T) 구멍 4개.
  M_FrontCap   : 봉 위쪽 반쪽 클램프. 윗면이 베드 쪽 (뒤집어서 출력).
  M_DownCamBase: 하방 카메라(Arducam B0200) 받침. 핀 4개가 보드 구멍에 들어가고, 케이블 타이 2개로 보드를 묶음.
                 M3x10 2개로 판 밑에 고정 (너트는 판 윗면 너트 자리). 윗면을 베드에 (뒤집어서) 출력.
체결: M3x10 4개 (캡 위에서) -> 받침 윗면 M3 열압입 인서트 4개.
     A8 mini: 동봉 M2.5x8 4개 (A8 장착판 나사 기둥), GIMB-2T: 댐퍼를 판 구멍에 끼움.

먼저 S500_Base, S500_Payload를 실행한 뒤 실행합니다. 좌표와 단위는 같습니다 (+X 기수, mm).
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
PART_NAMES = ('M_FrontPlate', 'M_FrontCap', 'M_DownCamBase')
DCAM_HALF = 19.71                          # Arducam B0200 보드 반폭 (STEP 39.4)
DCAM_CONN = (-10.91, -3.41, 11.68, 15.68)  # 뒷면 커넥터 (STEP X0, X1, Z0, Z1) -> 세계 X, Y (+dc_x, +dc_y)


def hex_prism(B, cx, cy, za, zb, af):
    """맞변 af인 육각 기둥 (너트 자리)"""
    h = None
    for ang in (0.0, 60.0, 120.0):
        a = math.radians(ang)
        s_ = B.box((cx, cy, (za + zb) / 2), (af, af * 2, zb - za), (math.cos(a), math.sin(a), 0), (-math.sin(a), math.cos(a), 0))
        if h is None:
            h = s_
        else:
            B.tbm().booleanOperation(h, s_, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    return h
RESET_PARAMS = False
SHOW_MESSAGE = True

# 프레임 CAD 측정값 (배터리 봉)
CAD_ROD_Y = 29.5        # 봉 중심 |Y|
CAD_ROD_R = 5.01        # 봉 반지름
CAD_ROD_END_X = 124.0   # 봉 끝 |X|
CAD_HANGER_X_MAX = 70.72  # 봉 고정링 바깥 끝 |X| (판이 이보다 앞에 있어야 함)

PARAMS = [
    ('fmc_clamp_x0', '100 mm', 'mm', '클램프 뒤끝 X, 배터리 최대 전진(91.5)·A8 볼트 머리(99.3)보다 앞 [설계값]'),
    ('fmc_clamp_len', '23 mm', 'mm', '클램프 길이 X (A8 앞쪽 볼트 머리 124.7보다 뒤) [설계값]'),
    ('fmc_clamp_hw', '46 mm', 'mm', '클램프 반폭 Y [설계값]'),
    ('fmc_cap_t', '8.5 mm', 'mm', '캡 윗면 높이, 봉 중심 기준 [설계값]'),
    ('fmc_gap', '0.5 mm', 'mm', '캡-받침 사이 조임 여유 [설계값]'),
    ('fmc_groove_clr', '0.15 mm', 'mm', '봉 홈 반지름 여유 [설계값]'),
    ('fmc_bolt_yi', '12 mm', 'mm', '안쪽 볼트 |Y| [설계값]'),
    ('fmc_bolt_yo', '40 mm', 'mm', '바깥쪽 볼트 |Y| [설계값]'),
    ('fmc_rib_t', '4 mm', 'mm', '리브 두께 [설계값]'),
    ('fmc_rib_h', '8 mm', 'mm', '리브 높이 (판 윗면부터) [설계값]'),
    ('fmc_corner_r', '6 mm', 'mm', '판 모서리 반지름 [설계값]'),
    ('a8_hole_dx', '30 mm', 'mm', 'A8 mini 장착 구멍 간격 X [공식 매뉴얼 v1.10 도면]'),
    ('a8_hole_dy', '25 mm', 'mm', 'A8 mini 장착 구멍 간격 Y [공식 매뉴얼 v1.10 도면]'),
    ('a8_hole_d', '2.8 mm', 'mm', 'A8 mini 구멍 지름, M2.5x8 관통 (도면 Ø2.7) [설계값]'),
    ('gb_damper', '64 mm', 'mm', 'GIMB-2T 댐퍼 간격 (정사각) [Thingiverse 1955735 원본]'),
    ('gb_hole_d', '8.7 mm', 'mm', 'GIMB-2T 댐퍼 목 구멍 [Thingiverse 원본]'),
    ('gb_flange_d', '16 mm', 'mm', 'GIMB-2T 댐퍼 턱 지름 (판 윗면) [Thingiverse 원본]'),
    ('gb_flange_depth', '3 mm', 'mm', 'GIMB-2T 댐퍼 턱 깊이 [Thingiverse 원본]'),
    ('dc_ins_d', '3.2 mm', 'mm', '하방 카메라용 M2 열압입 인서트 구멍 지름 [일반값, 인서트 규격 확인]'),
    ('ins_d', '4.2 mm', 'mm', 'M3 열압입 인서트 구멍 지름 [일반값, 인서트 규격 확인]'),
    ('ins_depth', '6 mm', 'mm', 'M3 인서트 구멍 깊이 [일반값]'),
    ('bolt_d', '3.4 mm', 'mm', 'M3 관통 구멍 [사양서]'),
    ('cbore_d', '6.2 mm', 'mm', 'M3 볼트 머리 자리 지름 [일반값]'),
    ('cbore_depth', '3.2 mm', 'mm', 'M3 볼트 머리 자리 깊이 [일반값]'),
    ('nut_af', '5.8 mm', 'mm', 'M3 너트 자리 맞변 (너트 5.5 + 여유), 인서트 대신 [설계값]'),
    ('nut_depth', '2.8 mm', 'mm', 'M3 너트 자리 깊이 (너트 두께 2.4) [설계값]'),
    ('dcb_bolt_dx', '7 mm', 'mm', '하방 카메라 받침 M3 볼트 X 반간격 (카메라 중심 기준) [설계값]'),
    ('dcb_bolt_dy', '-3 mm', 'mm', '하방 카메라 받침 M3 볼트 Y (카메라 중심 기준, 뒷면 커넥터 반대쪽) [설계값]'),
    ('dcb_top_t', '3.5 mm', 'mm', '카메라 받침 윗판 두께 (앞쪽 판 밑면에 닿음) [설계값]'),
    ('dcb_tie_y', '11 mm', 'mm', '케이블 타이 줄 |Y| (카메라 중심 기준, 렌즈 받침 22x15 바깥) [설계값]'),
    ('dcb_tie_w', '5 mm', 'mm', '케이블 타이 홈 폭 (타이 4.8 mm까지) [설계값]'),
    ('dcb_tie_d', '2.5 mm', 'mm', '케이블 타이 홈 깊이 (받침 윗면) [설계값]'),
    ('petg_density', '1.27', '', 'PETG 밀도 g/cm3 [일반값]'),
    ('petg_fill', '0.8', '', '출력 충전율 환산 (벽 4겹+채움 40% 기준) [추정]'),
]


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def get_params(design, names_units):
    vals = {}
    for name, unit in names_units:
        p = design.userParameters.itemByName(name)
        if p is None:
            raise RuntimeError('매개변수 없음: ' + name + ' (S500_Payload를 먼저 실행하세요)')
        v = p.value
        vals[name] = v * 10.0 if unit == 'mm' else (math.degrees(v) if unit == 'deg' else v)
    return vals


def load_own_params(design):
    ups = design.userParameters
    for name in ('lg_hole_dx', 'lg_hole_dy', 'lg_hole_d'):
        p = ups.itemByName(name)
        if p is not None:
            try:
                p.deleteMe()
            except Exception:
                pass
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


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    B = None
    try:
        B = load_mod('S500_Base_lib', os.path.join(SCRIPTS, 'S500_Base', 'S500_Base.py'))
        B.OUT_DIR = OUT_DIR
        B.LOOKS.update({'petg': (235, 125, 35, None), 'petg_cap': (245, 170, 60, None)})
        box, cyl, union, subtract, part = B.box, B.cyl, B.union, B.subtract, B.part

        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
        for need in ('S500_BASE', 'S500_PAYLOAD'):
            if need not in occs:
                raise RuntimeError(need + '가 없습니다. S500_Base, S500_Payload를 먼저 실행하세요.')

        # 앞쪽 마운트 부품만 다시 만듦 (다른 마운트는 유지)
        mounts = occs.get(ROOT_NAME)
        if mounts is None:
            mounts = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            mounts.component.name = ROOT_NAME
        for i in reversed(range(mounts.childOccurrences.count)):
            o = mounts.childOccurrences.item(i)
            if o.component.name in PART_NAMES:
                o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()

        Q = get_params(design, [('fm_x', 'mm'), ('fm_y', 'mm'), ('fm_len', 'mm'), ('fm_w', 'mm'), ('fm_t', 'mm'),
                                ('fm_slot', 'mm'), ('fm_slot_len', 'mm'), ('fm_saddle', 'mm'),
                                ('a8_x', 'mm'), ('a8_y', 'mm'), ('lg_x', 'mm'), ('lg_y', 'mm')])
        P = load_own_params(design)
        dz = -B.CAD_FRAME_PLATE_MID_Y
        zc = B.CAD_FRAME_ROD_CENTER_Y + dz          # 봉 중심 Z
        z_top = zc - Q['fm_saddle']                 # 판 윗면
        z_bot = z_top - Q['fm_t']                   # 판 밑면 (탑재물이 매달리는 면)
        x0 = Q['fm_x'] - Q['fm_len'] / 2
        x1 = Q['fm_x'] + Q['fm_len'] / 2
        y0 = Q['fm_y'] - Q['fm_w'] / 2
        y1 = Q['fm_y'] + Q['fm_w'] / 2
        notes = []
        if x0 < CAD_HANGER_X_MAX + 1:
            notes.append('판 뒤끝 X {:.1f}가 봉 고정링(X {:.1f})과 가까움'.format(x0, CAD_HANGER_X_MAX))
        r_c = P['fmc_corner_r']
        rg = CAD_ROD_R + P['fmc_groove_clr']
        cx0, cx1 = P['fmc_clamp_x0'], P['fmc_clamp_x0'] + P['fmc_clamp_len']
        if cx1 > CAD_ROD_END_X + 0.01:
            notes.append('클램프 앞끝 X {:.1f}가 봉 끝(X {:.1f})을 넘음'.format(cx1, CAD_ROD_END_X))
        hw = P['fmc_clamp_hw']
        zm = (z_top + z_bot) / 2

        # ---- 판 (모서리 둥근 사각형) ----
        plate = box((Q['fm_x'], Q['fm_y'], zm), (Q['fm_len'] - 2 * r_c, Q['fm_w'], Q['fm_t']))
        union(plate, box((Q['fm_x'], Q['fm_y'], zm), (Q['fm_len'], Q['fm_w'] - 2 * r_c, Q['fm_t'])))
        for xx in (x0 + r_c, x1 - r_c):
            for yy in (y0 + r_c, y1 - r_c):
                union(plate, cyl((xx, yy, z_bot), (xx, yy, z_top), r_c))
        # 배터리 통로 홈 (뒤끝부터 s_end까지 전체 폭, 안쪽 모서리 R3)
        s_hw = Q['fm_slot'] / 2
        s_end = x0 + Q['fm_slot_len']
        rr = 3.0
        slot = box(((x0 - 1 + s_end - rr) / 2, 0, zm), (s_end - rr - x0 + 1, Q['fm_slot'], Q['fm_t'] + 2))
        union(slot, box(((x0 - 1 + s_end) / 2, 0, zm), (s_end - x0 + 1, Q['fm_slot'] - 2 * rr, Q['fm_t'] + 2)))
        for s in (1, -1):
            union(slot, cyl((s_end - rr, s * (s_hw - rr), z_bot - 1), (s_end - rr, s * (s_hw - rr), z_top + 1), rr))
        subtract(plate, slot)
        # ---- 봉 받침 (아래 반쪽 클램프) ----
        saddle = box(((cx0 + cx1) / 2, 0, (z_top + zc) / 2), (cx1 - cx0, 2 * hw, zc - z_top))
        union(plate, saddle)
        # ---- 보강 리브: 클램프 바로 바깥을 따라 앞뒤 방향 (A8 볼트·짐벌 댐퍼 자리를 피함) ----
        rt, rh = P['fmc_rib_t'], P['fmc_rib_h']
        zr = z_top + rh / 2
        for s in (1, -1):
            union(plate, box(((x0 + x1) / 2, s * (hw + rt / 2), zr), (x1 - x0 - 2, rt, rh)))
        # 봉 홈 (판+받침에서 파냄)
        for s in (1, -1):
            subtract(plate, cyl((cx0 - 1, s * CAD_ROD_Y, zc), (cx1 + 1, s * CAD_ROD_Y, zc), rg))
        # 인서트 구멍 (받침 윗면에서 아래로)
        bx = (cx0 + cx1) / 2
        bolt_pts = [(bx, s * P['fmc_bolt_yi']) for s in (1, -1)] + [(bx, s * P['fmc_bolt_yo']) for s in (1, -1)]
        for (bxp, byp) in bolt_pts:     # M3 열압입 인서트 구멍 (받침 윗면에서 아래로)
            subtract(plate, cyl((bxp, byp, zc - P['ins_depth']), (bxp, byp, zc + 1), P['ins_d'] / 2))
        # 탑재물 구멍 (관통)
        holes = []
        for sx in (1, -1):
            for sy in (1, -1):
                px_ = Q['a8_x'] + sx * P['a8_hole_dx'] / 2
                py_ = Q['a8_y'] + sy * P['a8_hole_dy'] / 2
                holes.append(('A8 M2.5', round(px_, 1), round(py_, 1), P['a8_hole_d']))
                subtract(plate, cyl((px_, py_, z_bot - 1), (px_, py_, z_top + rh + 1), P['a8_hole_d'] / 2))
        # GIMB-2T 댐퍼 자리: 원래 짐벌 윗판을 이 판이 대신함 (Thingiverse 1955735 방식)
        for sx in (1, -1):
            for sy in (1, -1):
                px_ = Q['lg_x'] + sx * P['gb_damper'] / 2
                py_ = Q['lg_y'] + sy * P['gb_damper'] / 2
                holes.append(('GIMB-2T damper', round(px_, 1), round(py_, 1), P['gb_hole_d']))
                subtract(plate, cyl((px_, py_, z_bot - 1), (px_, py_, z_top + rh + 1), P['gb_hole_d'] / 2))
                subtract(plate, cyl((px_, py_, z_top - P['gb_flange_depth']), (px_, py_, z_top + rh + 1), P['gb_flange_d'] / 2))
                if px_ - P['gb_flange_d'] / 2 < x0 + 1 or px_ + P['gb_flange_d'] / 2 > x1 - 1:
                    notes.append('짐벌 댐퍼 턱이 판 가장자리에 가까움: X {:.1f}'.format(px_))
        # 하방 카메라 (Arducam B0200) M2 열압입 인서트 자리: 판 밑면에서 5 mm (받침 블록 아래는 막힌 구멍)
        def _opt(name, unit, default):
            p_ = design.userParameters.itemByName(name)
            return default if p_ is None else (p_.value * 10.0 if unit == 'mm' else p_.value)
        # 하방 카메라: 출력 받침(M_DownCamBase)을 M3 볼트 2개로 판 밑에 고정, 너트는 판 윗면 너트 자리
        dc_bolts, dcb_body, dc_info = [], None, None
        if _opt('dc_on_front', '', 0) >= 0.5:
            dcx, dcy, hs = _opt('dc_x', 'mm', 135.0), _opt('dc_y', 'mm', -2.0), _opt('dc_hole_sp', 'mm', 34.0) / 2
            dc_bolts = [(dcx - P['dcb_bolt_dx'], dcy + P['dcb_bolt_dy']), (dcx + P['dcb_bolt_dx'], dcy + P['dcb_bolt_dy'])]
            for (px_, py_) in dc_bolts:
                holes.append(('DownCam base M3', round(px_, 1), round(py_, 1), P['bolt_d']))
                subtract(plate, cyl((px_, py_, z_bot - 1), (px_, py_, z_top + 1), P['bolt_d'] / 2))
                subtract(plate, hex_prism(B, px_, py_, z_top - P['nut_depth'], z_top + 1, P['nut_af']))
                if not (x0 + 4 < px_ < x1 - 4):
                    notes.append('카메라 받침 볼트가 판 가장자리에 가까움: X {:.1f}'.format(px_))
            # 받침 (세계 좌표): 윗판 + 보드 구멍 자리 기둥(핀) + 볼트 기둥 + 커넥터 창 + 타이 홈
            z_pcb_back = z_bot - _opt('dc_standoff', 'mm', 8.0)
            tt = P['dcb_top_t']
            hw_ = DCAM_HALF
            dcb = box((dcx, dcy, z_bot - tt / 2), (2 * hw_, 2 * hw_, tt))
            for sx in (1, -1):
                for sy in (1, -1):
                    cx_, cy_ = dcx + sx * hs, dcy + sy * hs
                    union(dcb, cyl((cx_, cy_, z_pcb_back), (cx_, cy_, z_bot - tt + 0.5), 3.0))
                    union(dcb, cyl((cx_, cy_, z_pcb_back - 1.0), (cx_, cy_, z_pcb_back + 0.2), 1.1))   # 위치 핀 Ø2.2 (보드 구멍 Ø2.5)
            for (px_, py_) in dc_bolts:
                union(dcb, cyl((px_, py_, z_pcb_back), (px_, py_, z_bot - tt + 0.5), 4.0))
            for (px_, py_) in dc_bolts:
                subtract(dcb, cyl((px_, py_, z_pcb_back - 1), (px_, py_, z_bot + 1), P['bolt_d'] / 2))
                subtract(dcb, cyl((px_, py_, z_pcb_back - 1), (px_, py_, z_pcb_back + 3.4), P['cbore_d'] / 2))
            cx0_, cx1_ = dcx + DCAM_CONN[0] - 2.0, dcx + DCAM_CONN[1] + 2.0
            subtract(dcb, box(((cx0_ + cx1_) / 2, dcy + (DCAM_CONN[2] - 2.0 + hw_ + 1) / 2, (z_pcb_back + z_bot) / 2),
                              (cx1_ - cx0_, hw_ + 1 - (DCAM_CONN[2] - 2.0), z_bot - z_pcb_back + 2)))
            for sy in (1, -1):
                subtract(dcb, box((dcx, dcy + sy * P['dcb_tie_y'], z_bot - P['dcb_tie_d'] / 2 + 0.5),
                                  (2 * hw_ + 2, P['dcb_tie_w'], P['dcb_tie_d'] + 1)))
            dcb_body = dcb
            bolt_dc = (z_bot - (z_pcb_back + 3.4)) + (z_top - z_bot) - 0.4
            dc_info = {'bolts': [[round(x, 1), round(y, 1)] for x, y in dc_bolts], 'pcb_back_z': round(z_pcb_back, 2),
                       'bolt_min_len_mm': round(bolt_dc, 1), 'bolt': 'M3x10 x2 + M3 너트 x2 (판 윗면 너트 자리)',
                       'ties': '케이블 타이 2개 (폭 4.8 mm 이하), 받침 윗면 홈 -> 받침 양 끝 -> 보드 앞면 (렌즈 받침 바깥)'}

        # ---- 캡 (위쪽 반쪽 클램프) ----
        zc0 = zc + P['fmc_gap']
        zc1 = zc + P['fmc_cap_t']
        cap = box(((cx0 + cx1) / 2, 0, (zc0 + zc1) / 2), (cx1 - cx0, 2 * hw, zc1 - zc0))
        for s in (1, -1):
            subtract(cap, cyl((cx0 - 1, s * CAD_ROD_Y, zc), (cx1 + 1, s * CAD_ROD_Y, zc), rg))
        for (bxp, byp) in bolt_pts:
            subtract(cap, cyl((bxp, byp, zc0 - 1), (bxp, byp, zc1 + 1), P['bolt_d'] / 2))
            subtract(cap, cyl((bxp, byp, zc1 - P['cbore_depth']), (bxp, byp, zc1 + 1), P['cbore_d'] / 2))

        # ---- Fusion에 추가 ----
        dens, fill = P['petg_density'], P['petg_fill']
        made = {}
        todo = [('M_FrontPlate', plate, 'petg'), ('M_FrontCap', cap, 'petg_cap')]
        if dcb_body is not None:
            todo.append(('M_DownCamBase', dcb_body, 'petg_cap'))
            # 예전 금속 스탠드오프 더미(S500_Payload)는 받침이 대신하므로 지움
            pay_ = occs.get('S500_PAYLOAD')
            if pay_ is not None:
                for i in reversed(range(pay_.childOccurrences.count)):
                    o = pay_.childOccurrences.item(i)
                    if o.component.name == 'P_DownCameraStandoffs':
                        o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()
                        B.log('P_DownCameraStandoffs 삭제 (출력 받침으로 바뀜)')
        for cname, body, look in todo:
            mass = body.volume * dens * fill
            occ_px, items = B.add_dummy_component(design, mounts, cname,
                                                  [part(cname.replace('M_', ''), body, look, 'm_' + cname, mass)])
            b = items[0][0]
            B.apply_group_mass(app, design, 'm_' + cname, [b], mass)
            B.set_look(app, design, b, look)
            bb = b.boundingBox
            made[cname] = {'body': b, 'occ': occ_px, 'mass_g': round(b.physicalProperties.mass * 1000, 1),
                           'size_mm': [round((bb.maxPoint.x - bb.minPoint.x) * 10, 1),
                                       round((bb.maxPoint.y - bb.minPoint.y) * 10, 1),
                                       round((bb.maxPoint.z - bb.minPoint.z) * 10, 1)]}

        # ---- 간섭 / 시야 ----
        ents = []
        for nm in ('S500_BASE', 'S500_PAYLOAD', 'S500_FOV'):
            o = occs.get(nm)
            if o:
                for i in range(o.childOccurrences.count):
                    c = o.childOccurrences.item(i)
                    if c.component.name != 'P_Jetson':   # 상세 형상 대신 외곽 확보 공간(S500_FOV)으로 검사
                        ents.append(c)
        ents += [v['body'] for v in made.values()]
        raw = B.check_interference(design, ents, B.entity_label)
        physical, fov_block, errs = [], [], []
        for r_ in raw:
            if 'error' in r_:
                errs.append(r_['error'])
                continue
            a, b_ = r_['a'], r_['b']
            if ROOT_NAME not in a and ROOT_NAME not in b_:
                continue
            other = b_ if ROOT_NAME in a else a
            if 'S500_FOV' in other or 'FOV_' in other or 'KeepOut' in other:
                fov_block.append({'fov': other.split('/')[-1], 'volume_mm3': r_['volume_mm3']})
            else:
                physical.append(r_)

        # ---- STL 내보내기 (출력 확인용) ----
        stl_dir = os.path.join(OUT_DIR, 'stl')
        os.makedirs(stl_dir, exist_ok=True)
        stl_files = []
        em = design.exportManager
        for cname, v in made.items():
            try:
                path = os.path.join(stl_dir, cname + '.stl')
                opt = em.createSTLExportOptions(v['body'], path)
                opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
                em.execute(opt)
                stl_files.append(os.path.basename(path))
            except Exception:
                B.log('STL 내보내기 실패: ' + cname + ' ' + traceback.format_exc().splitlines()[-1])

        # ---- 화면: 마운트 근접 (시야 숨김) ----
        fov = occs.get('S500_FOV')
        if fov:
            fov.isLightBulbOn = False
        vp = app.activeViewport
        shots = []
        for name, d, up in (('front_mount_iso', (1, -1.2, 0.9), (0, 0, 1)),
                            ('front_mount_under', (0.6, -0.8, -1.0), (0, 0, 1)),
                            ('front_mount_side', (0, -1, 0), (0, 0, 1))):
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
            tgt = adsk.core.Point3D.create(Q['fm_x'] / 10.0, Q['fm_y'] / 10.0, (z_bot - 20) / 10.0)
            v = adsk.core.Vector3D.create(*d)
            v.normalize()
            v.scaleBy(100.0)
            cam.target = tgt
            cam.eye = adsk.core.Point3D.create(tgt.x + v.x, tgt.y + v.y, tgt.z + v.z)
            cam.upVector = adsk.core.Vector3D.create(*up)
            cam.isFitView = False
            cam.viewExtents = 22.0
            vp.camera = cam
            adsk.doEvents()
            cam = vp.camera              # 원근->직교 전환 직후 첫 지정은 확대 범위가 반영되지 않아 한 번 더 지정
            cam.isFitView = False
            cam.viewExtents = 22.0
            vp.camera = cam
            adsk.doEvents()
            vp.refresh()
            path = os.path.join(OUT_DIR, name + '.png')
            vp.saveAsImageFile(path, 1600, 1200)
            shots.append(os.path.basename(path))
        if fov:
            fov.isLightBulbOn = True

        # 전체 질량/CG (기체 + 탑재물 + 마운트, 시야 원뿔 제외)
        tm, mx_, my_, mz_ = 0.0, 0.0, 0.0, 0.0
        for nm in ('S500_BASE', 'S500_PAYLOAD', ROOT_NAME):
            o = occs.get(nm) if nm != ROOT_NAME else mounts
            if o is None:
                continue
            pp = o.physicalProperties
            m = pp.mass * 1000
            c = pp.centerOfMass
            tm += m
            mx_ += m * c.x * 10
            my_ += m * c.y * 10
            mz_ += m * c.z * 10
        total = {'mass_g': round(tm, 1), 'cg_mm': [round(mx_ / tm, 1), round(my_ / tm, 1), round(mz_ / tm, 1)]}

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'total_with_mounts': total,
            'levels_mm': {'rod_center_z': round(zc, 2), 'plate_top_z': round(z_top, 2), 'plate_bottom_z': round(z_bot, 2),
                          'cap_top_z': round(zc1, 2), 'plate_x': [round(x0, 1), round(x1, 1)], 'plate_y': [round(y0, 1), round(y1, 1)],
                          'clamp_x': [cx0, cx1]},
            'parts': {k: {'mass_g': v['mass_g'], 'size_mm': v['size_mm']} for k, v in made.items()},
            'bolts_m3': [[round(x, 1), round(y, 1)] for x, y in bolt_pts],
            'fasteners': {'cap': 'M3x10 x4 -> 받침 윗면 M3 열압입 인서트 x4', 'a8': 'A8 mini 동봉 M2.5x8 x4',
                          'down_camera': dc_info},
            'payload_holes': holes,
            'physical_interference': physical,
            'fov_blocked_by_mount': fov_block,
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
        if SHOW_MESSAGE:
            ui.messageBox('앞쪽 마운트 생성 완료\n판 {} g, 캡 {} g\n물리 간섭 {}건, 시야 가림 {}건\n결과: {}'.format(
                made['M_FrontPlate']['mass_g'], made['M_FrontCap']['mass_g'], len(physical), len(fov_block), OUT_DIR),
                'S500_FrontMount')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_FrontMount')
        if not SHOW_MESSAGE:
            raise
