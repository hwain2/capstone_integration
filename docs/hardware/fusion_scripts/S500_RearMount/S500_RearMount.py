# -*- coding: utf-8 -*-
"""
S500 뒤쪽 마운트 (광통신 짐벌용) - 사양서 8장 5단계, PETG 3D 프린팅, M3 열압입 인서트

부품 M_RearMount (한 덩어리, S500_MOUNTS 아래):
  - U자 판 (두께 rm_t): 가운데 배터리 통로(폭 2*rmc_slot_hw)를 비워 두고 뒤쪽에서 좌우를 이음.
    통로 끝(rmc_stop_x)이 배터리 뒤쪽 멈춤면 -> 배터리가 짐벌에 닿지 않음.
  - 봉 클램프 2개 (좌우 봉 각각, 배터리 통로를 가로지르지 않음): 봉을 감싸는 슬리브 + 바깥쪽 가로 틈,
    M3 볼트 2개씩으로 조임. 봉 뒤 끝에서 밀어 끼움.
    클램프가 하판(PDB) 바로 아래라 위에서 공구가 안 들어가므로, 볼트는 판 밑에서 넣고
    인서트는 출력 후 슬리브 윗면에 미리 압입.
  - GIMB-2T 댐퍼 자리 4개 (Thingiverse 1955735 원본 방식: Ø8.7 구멍 + 윗면 Ø16 x 3 턱).
    짐벌 원래 윗판을 이 판이 대신함.
  - 리브: 바깥 가장자리, 통로 양옆(배터리 안내 겸용), 통로 끝(멈춤면), 뒤 가장자리. 짐벌 배선 구멍.
먼저 S500_Base, S500_Payload를 실행한 뒤 실행합니다. 좌표/단위는 같음 (+X 기수, +Y 좌측, +Z 위, mm).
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
PART_NAMES = ('M_RearMount',)
RESET_PARAMS = False
SHOW_MESSAGE = True

# 프레임 CAD 측정값
CAD_ROD_Y = 29.5          # 배터리 봉 중심 |Y|
CAD_ROD_R = 5.01          # 봉 반지름
CAD_ROD_END_X = 124.0     # 봉 끝 |X|
CAD_HANGER_X_MAX = 70.72  # 봉 고정링 바깥 끝 |X|
CAD_PDB_REAR_X = -95.51   # 하판(PDB) 뒤끝 X
GIMBAL_LOWER_HALF = 25.0  # GIMB-2T 아래 댐퍼판 반폭 (S500_Models 모델값)

PARAMS = [
    ('rmc_plate_front', '-73 mm', 'mm', '판 앞끝 X (봉 고정링 뒤끝 -70.7보다 뒤) [설계값]'),
    ('rmc_clamp_x1', '-74 mm', 'mm', '클램프 앞끝 X [설계값]'),
    ('rmc_clamp_len', '24 mm', 'mm', '클램프 길이 X [설계값]'),
    ('rmc_plate_hw', '48 mm', 'mm', '판 반폭 Y [설계값]'),
    ('rmc_slot_hw', '19 mm', 'mm', '배터리 통로 반폭 (배터리 34 mm + 양쪽 2 mm) [설계값]'),
    ('rmc_stop_x', '-112 mm', 'mm', '배터리 뒤쪽 멈춤면 X (짐벌 아래판 앞끝보다 앞) [설계값]'),
    ('rmc_rear_margin', '8 mm', 'mm', '뒤 댐퍼 턱 바깥에서 판 뒤끝까지 [설계값]'),
    ('rmc_corner_r', '6 mm', 'mm', '판 뒤 모서리 반지름 [설계값]'),
    ('rmc_wall', '3.5 mm', 'mm', '슬리브 안쪽 벽 두께 [설계값]'),
    ('rmc_bore_clr', '0.15 mm', 'mm', '봉 구멍 반지름 여유 [설계값]'),
    ('rmc_clamp_top', '9.5 mm', 'mm', '봉 중심에서 슬리브 윗면까지 (PDB 아래 3.5 mm 여유) [설계값]'),
    ('rmc_slit', '1 mm', 'mm', '조임 틈 두께 [설계값]'),
    ('rmc_bolt_y', '41.5 mm', 'mm', '조임 볼트 |Y| [설계값]'),
    ('rmc_bolt_dx', '5 mm', 'mm', '조임 볼트 위치, 클램프 양 끝에서 [설계값]'),
    ('rmc_rib_t', '4 mm', 'mm', '리브 두께 [설계값]'),
    ('rmc_rib_h', '8 mm', 'mm', '리브 높이 (판 윗면부터) [설계값]'),
    ('rmc_cable_l', '30 mm', 'mm', '짐벌 배선 구멍 길이 X [설계값]'),
    ('rmc_cable_w', '12 mm', 'mm', '짐벌 배선 구멍 폭 Y [설계값]'),
]


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def need(design, name, unit):
    p = design.userParameters.itemByName(name)
    if p is None:
        raise RuntimeError('매개변수 없음: ' + name + ' (S500_Payload를 먼저 실행하세요)')
    return p.value * 10.0 if unit == 'mm' else p.value


def opt(design, name, unit, default):
    p = design.userParameters.itemByName(name)
    if p is None:
        return default
    return p.value * 10.0 if unit == 'mm' else p.value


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


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    B = None
    try:
        B = load_mod('S500_Base_lib', os.path.join(SCRIPTS, 'S500_Base', 'S500_Base.py'))
        B.OUT_DIR = OUT_DIR
        B.LOOKS.update({'petg_rear': (215, 110, 30, None)})
        box, cyl, union, subtract, part = B.box, B.cyl, B.union, B.subtract, B.part

        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
        for nm in ('S500_BASE', 'S500_PAYLOAD'):
            if nm not in occs:
                raise RuntimeError(nm + '가 없습니다. S500_Base, S500_Payload를 먼저 실행하세요.')
        mounts = occs.get(ROOT_NAME)
        if mounts is None:
            mounts = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            mounts.component.name = ROOT_NAME
        for i in reversed(range(mounts.childOccurrences.count)):
            o = mounts.childOccurrences.item(i)
            if o.component.name in PART_NAMES:
                o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()

        P = load_own_params(design)
        ox, oy = need(design, 'og_x', 'mm'), need(design, 'og_y', 'mm')
        t = need(design, 'rm_t', 'mm')
        saddle = need(design, 'fm_saddle', 'mm')
        S = {
            'gb_damper': opt(design, 'gb_damper', 'mm', 64.0), 'gb_hole_d': opt(design, 'gb_hole_d', 'mm', 8.7),
            'gb_flange_d': opt(design, 'gb_flange_d', 'mm', 16.0), 'gb_flange_depth': opt(design, 'gb_flange_depth', 'mm', 3.0),
            'ins_d': opt(design, 'ins_d', 'mm', 4.2), 'ins_depth': opt(design, 'ins_depth', 'mm', 6.0),
            'bolt_d': opt(design, 'bolt_d', 'mm', 3.4), 'cbore_d': opt(design, 'cbore_d', 'mm', 6.2),
            'cbore_depth': opt(design, 'cbore_depth', 'mm', 3.2),
            'nut_af': opt(design, 'nut_af', 'mm', 5.8), 'nut_depth': opt(design, 'nut_depth', 'mm', 2.8),
            'petg_density': opt(design, 'petg_density', '', 1.27), 'petg_fill': opt(design, 'petg_fill', '', 0.8),
        }

        def hex_prism(cx, cy, za, zb, af):
            h_ = None
            for ang in (0.0, 60.0, 120.0):
                a = math.radians(ang)
                s_ = box((cx, cy, (za + zb) / 2), (af, af * 2, zb - za), (math.cos(a), math.sin(a), 0), (-math.sin(a), math.cos(a), 0))
                if h_ is None:
                    h_ = s_
                else:
                    B.tbm().booleanOperation(h_, s_, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            return h_
        bat_l = opt(design, 'bat_l', 'mm', 153.0)
        bat_t = opt(design, 'bat_t', 'mm', 34.0)
        bat_x = opt(design, 'bat_x', 'mm', 0.0)
        m_bat = opt(design, 'm_bat', '', 499.0)

        dz = -B.CAD_FRAME_PLATE_MID_Y
        zc = B.CAD_FRAME_ROD_CENTER_Y + dz          # 봉 중심 Z
        z_top = zc - saddle                         # 판 윗면 (앞쪽 마운트와 같은 높이)
        z_bot = z_top - t                           # 판 밑면 = 짐벌 댐퍼 윗면
        zm = (z_top + z_bot) / 2
        z_pdb_bot = B.CAD_FRAME_BP_BOTTOM_Y + dz
        h = S['gb_damper'] / 2
        fl = S['gb_flange_d'] / 2
        x_front = P['rmc_plate_front']
        x_rear = ox - h - fl - P['rmc_rear_margin']
        hw, shw, stop, rc = P['rmc_plate_hw'], P['rmc_slot_hw'], P['rmc_stop_x'], P['rmc_corner_r']
        cx1 = P['rmc_clamp_x1']
        cx0 = cx1 - P['rmc_clamp_len']
        rb = CAD_ROD_R + P['rmc_bore_clr']
        y_in = CAD_ROD_Y - rb - P['rmc_wall']       # 슬리브 안쪽 면 |Y|
        z_ct = zc + P['rmc_clamp_top']              # 슬리브 윗면
        sl = P['rmc_slit']
        rt, rh = P['rmc_rib_t'], P['rmc_rib_h']

        notes = []
        if x_front > -(CAD_HANGER_X_MAX + 1):
            notes.append('판 앞끝 X {:.1f}가 봉 고정링(-70.7)과 1 mm 이내'.format(x_front))
        if cx1 > x_front:
            notes.append('클램프 앞끝이 판 앞끝보다 앞')
        if cx0 < -CAD_ROD_END_X:
            notes.append('클램프 뒤끝 X {:.1f}가 봉 끝(-124)을 넘음'.format(cx0))
        if ox + h + fl > cx0 - 1:
            notes.append('앞쪽 댐퍼 턱(X {:.1f})이 클램프 뒤끝(X {:.1f})과 1 mm 이내'.format(ox + h + fl, cx0))
        if stop < ox + GIMBAL_LOWER_HALF + 2:
            notes.append('배터리 멈춤면 X {:.1f}가 짐벌 아래판 앞끝 X {:.1f}와 2 mm 이내'.format(stop, ox + GIMBAL_LOWER_HALF))
        if y_in < shw + 0.5:
            notes.append('슬리브 안쪽 면 |Y| {:.1f}가 배터리 통로와 가까움'.format(y_in))
        if z_ct > z_pdb_bot - 2:
            notes.append('슬리브 윗면이 하판과 2 mm 이내')
        if z_ct - S['ins_depth'] < zc + sl / 2 + 2:
            notes.append('인서트 구멍이 조임 틈에 너무 가까움')
        if abs(oy) > 0.01:
            notes.append('짐벌 Y가 0이 아님: 판은 Y=0 기준으로 대칭이라 댐퍼 위치 확인 필요')

        # ---- 판: 뒤 모서리만 둥근 사각형 ----
        L = x_front - x_rear
        plate = box(((x_rear + rc + x_front) / 2, 0, zm), (L - rc, 2 * hw, t))
        union(plate, box(((x_rear + x_front) / 2, 0, zm), (L, 2 * (hw - rc), t)))
        for s in (1, -1):
            union(plate, cyl((x_rear + rc, s * (hw - rc), z_bot), (x_rear + rc, s * (hw - rc), z_top), rc))
        # 배터리 통로 (앞끝 열림, 멈춤면 쪽 안쪽 모서리 R2)
        rr = 2.0
        ch = box(((x_front + 1 + stop + rr) / 2, 0, zm), (x_front + 1 - stop - rr, 2 * shw, t + 2))
        union(ch, box(((x_front + 1 + stop) / 2, 0, zm), (x_front + 1 - stop, 2 * (shw - rr), t + 2)))
        for s in (1, -1):
            union(ch, cyl((stop + rr, s * (shw - rr), z_bot - 1), (stop + rr, s * (shw - rr), z_top + 1), rr))
        subtract(plate, ch)

        # ---- 봉 슬리브 블록 (좌우 봉 각각) ----
        for s in (1, -1):
            union(plate, box(((cx0 + cx1) / 2, s * (y_in + hw) / 2, (z_top + z_ct) / 2), (cx1 - cx0, hw - y_in, z_ct - z_top)))

        # ---- 리브 ----
        zr = z_top + rh / 2
        xr0 = x_rear + 2
        for s in (1, -1):
            union(plate, box(((xr0 + cx0) / 2, s * (hw - 2 - rt / 2), zr), (cx0 - xr0, rt, rh)))        # 바깥 가장자리
            union(plate, box(((xr0 + x_front) / 2, s * (shw + rt / 2), zr), (x_front - xr0, rt, rh)))   # 통로 옆 (배터리 안내)
        union(plate, box((stop - rt / 2, 0, zr), (rt, 2 * (shw + rt), rh)))                               # 멈춤면
        union(plate, box((xr0 + rt / 2, 0, zr), (rt, 2 * (hw - 2), rh)))                                  # 뒤 가장자리

        # ---- 봉 구멍, 조임 틈, 볼트 ----
        bolt_pts = []
        for s in (1, -1):
            subtract(plate, cyl((cx0 - 1, s * CAD_ROD_Y, zc), (cx1 + 1, s * CAD_ROD_Y, zc), rb))
            ys0, ys1 = CAD_ROD_Y, hw + 1
            subtract(plate, box(((cx0 + cx1) / 2, s * (ys0 + ys1) / 2, zc), (cx1 - cx0 + 0.4, ys1 - ys0, sl)))
            for bx in (cx0 + P['rmc_bolt_dx'], cx1 - P['rmc_bolt_dx']):
                by = s * P['rmc_bolt_y']
                bolt_pts.append((round(bx, 1), round(by, 1)))
                subtract(plate, cyl((bx, by, z_bot - 1), (bx, by, z_ct + 1), S['bolt_d'] / 2))
                subtract(plate, cyl((bx, by, z_bot - 1), (bx, by, z_bot + S['cbore_depth']), S['cbore_d'] / 2))
                subtract(plate, cyl((bx, by, z_ct - S['ins_depth']), (bx, by, z_ct + 1), S['ins_d'] / 2))

        # ---- GIMB-2T 댐퍼 자리 ----
        dampers = []
        for sx in (1, -1):
            for sy in (1, -1):
                dx_, dy_ = ox + sx * h, oy + sy * h
                dampers.append((round(dx_, 1), round(dy_, 1)))
                subtract(plate, cyl((dx_, dy_, z_bot - 1), (dx_, dy_, z_top + rh + 1), S['gb_hole_d'] / 2))
                subtract(plate, cyl((dx_, dy_, z_top - S['gb_flange_depth']), (dx_, dy_, z_top + rh + 1), fl))

        # ---- 짐벌 배선 구멍 ----
        cl, cw = P['rmc_cable_l'], P['rmc_cable_w']
        cable = box((ox, oy, zm), (cl - cw, cw, t + 2))
        for s in (1, -1):
            union(cable, cyl((ox + s * (cl - cw) / 2, oy, z_bot - 1), (ox + s * (cl - cw) / 2, oy, z_top + 1), cw / 2))
        subtract(plate, cable)

        # ---- Fusion에 추가 ----
        mass = plate.volume * S['petg_density'] * S['petg_fill']
        occ_px, items = B.add_dummy_component(design, mounts, 'M_RearMount',
                                              [part('RearMount', plate, 'petg_rear', 'm_M_RearMount', mass)])
        body = items[0][0]
        B.apply_group_mass(app, design, 'm_M_RearMount', [body], mass)
        B.set_look(app, design, body, 'petg_rear')
        bb = body.boundingBox
        size = [round((bb.maxPoint.x - bb.minPoint.x) * 10, 1), round((bb.maxPoint.y - bb.minPoint.y) * 10, 1),
                round((bb.maxPoint.z - bb.minPoint.z) * 10, 1)]

        # ---- 간섭 / 시야 (Jetson 상세 형상은 제외, 외곽 확보 공간으로 대신 검사) ----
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
            if c.component.name not in PART_NAMES:
                ents.append(c)
        ents.append(body)
        raw = B.check_interference(design, ents, B.entity_label)
        physical, fov_block, errs = [], [], []
        for r_ in raw:
            if 'error' in r_:
                errs.append(r_['error'])
                continue
            a, b_ = r_['a'], r_['b']
            if 'M_RearMount' not in a and 'M_RearMount' not in b_:
                continue
            other = b_ if 'M_RearMount' in a else a
            if 'S500_FOV' in other:
                fov_block.append({'with': other.split('/')[-1], 'volume_mm3': r_['volume_mm3']})
            else:
                physical.append({'with': other, 'volume_mm3': r_['volume_mm3']})

        # ---- STL ----
        stl_dir = os.path.join(OUT_DIR, 'stl')
        os.makedirs(stl_dir, exist_ok=True)
        stl_files = []
        try:
            path = os.path.join(stl_dir, 'M_RearMount.stl')
            em = design.exportManager
            o_ = em.createSTLExportOptions(body, path)
            o_.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
            em.execute(o_)
            stl_files.append(os.path.basename(path))
        except Exception:
            B.log('STL 내보내기 실패: ' + traceback.format_exc().splitlines()[-1])

        # ---- 전체 질량/CG ----
        tm = mx_ = my_ = mz_ = 0.0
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
        cg = [mx_ / tm, my_ / tm, mz_ / tm]
        bat_x_zero = bat_x - tm * cg[0] / m_bat
        fm_x, fm_len, fm_slot_len = opt(design, 'fm_x', 'mm', 114.0), opt(design, 'fm_len', 'mm', 84.0), opt(design, 'fm_slot_len', 'mm', 24.0)
        bat_range = [round(stop + bat_l / 2, 1), round(fm_x - fm_len / 2 + fm_slot_len - bat_l / 2, 1)]

        # 볼트 길이: 너트(2.4)를 다 지나고, 끝이 하판에서 1 mm 아래
        seat = z_bot + S['cbore_depth']
        bolt_len = [round((z_ct - S['ins_depth'] + 4) - seat, 1), round((z_pdb_bot - 1) - seat, 1)]

        # ---- 화면 ----
        vp = app.activeViewport
        try:
            vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
        except Exception:
            pass

        def shot(name, tgt_mm, d, extent_cm):
            for _ in range(2):   # 원근->직교 전환 직후 첫 지정은 확대 범위가 반영되지 않아 두 번 지정
                cam = vp.camera
                cam.isSmoothTransition = False
                cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
                tg = adsk.core.Point3D.create(tgt_mm[0] / 10, tgt_mm[1] / 10, tgt_mm[2] / 10)
                v = adsk.core.Vector3D.create(*d)
                v.normalize()
                v.scaleBy(120.0)
                cam.target = tg
                cam.eye = adsk.core.Point3D.create(tg.x + v.x, tg.y + v.y, tg.z + v.z)
                cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
                cam.isFitView = False
                cam.viewExtents = extent_cm
                vp.camera = cam
                adsk.doEvents()
                vp.refresh()
            p_ = os.path.join(OUT_DIR, name + '.png')
            vp.saveAsImageFile(p_, 1600, 1200)
            return os.path.basename(p_)

        shots = []
        fov = occs.get('S500_FOV')
        if fov:
            fov.isLightBulbOn = False
        cx_mid = (x_front + x_rear) / 2
        shots.append(shot('rear_installed_under', (cx_mid, 0, -60), (-0.9, 0.9, -0.7), 30))
        shots.append(shot('rear_installed_side', (cx_mid, 0, -50), (0.15, -1, 0.05), 30))
        state = {}
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            state[o.component.name] = o.isLightBulbOn
            o.isLightBulbOn = (o.component.name == ROOT_NAME)
        hidden = []
        for i in range(mounts.childOccurrences.count):
            c = mounts.childOccurrences.item(i)
            if c.component.name not in PART_NAMES and c.isLightBulbOn:
                c.isLightBulbOn = False
                hidden.append(c)
        shots.append(shot('rear_part_top', (cx_mid, 0, z_bot), (-1, 1.2, 1.1), 17))
        shots.append(shot('rear_part_bottom', (cx_mid, 0, z_bot), (-1, 1.2, -1.1), 17))
        for c in hidden:
            c.isLightBulbOn = True
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            if o.component.name in state:
                o.isLightBulbOn = state[o.component.name]
        vp.fit()

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'part': {'mass_g': round(body.physicalProperties.mass * 1000, 1), 'size_mm': size,
                     'x_range': [round(x_rear, 1), round(x_front, 1)], 'y_half': hw,
                     'z_range': [round(z_bot, 2), round(z_ct, 2)]},
            'clamp': {'x': [round(cx0, 1), round(cx1, 1)], 'bore_d': round(2 * rb, 2), 'slit_z': round(zc, 2),
                      'sleeve_inner_y': round(y_in, 2), 'sleeve_top_z': round(z_ct, 2), 'pdb_bottom_z': round(z_pdb_bot, 2)},
            'bolts_m3_from_below': bolt_pts,
            'bolt_length_ok_mm': bolt_len,
            'gimbal_damper_holes': dampers,
            'battery': {'stop_x': stop, 'allowed_bat_x': bat_range, 'bat_x_now': round(bat_x, 1),
                        'bat_x_for_cg_x_zero': round(bat_x_zero, 1)},
            'total_with_mounts': {'mass_g': round(tm, 1), 'cg_mm': [round(v, 1) for v in cg]},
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
            ui.messageBox('뒤쪽 마운트 생성 완료\n{} g, 물리 간섭 {}건, 시야 가림 {}건\n결과: {}'.format(
                report['part']['mass_g'], len(physical), len(fov_block), OUT_DIR), 'S500_RearMount')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_RearMount')
        if not SHOW_MESSAGE:
            raise
