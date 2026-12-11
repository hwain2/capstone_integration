# -*- coding: utf-8 -*-
"""
S500 배터리 받침 (사양서 8장 5단계) - PETG 3D 프린팅, M3 열압입 인서트, 20 mm 벨크로 스트랩 2개

배터리(Poly-Tronics 4S 5200, 153 x 34 x 44)를 두 배터리 봉 사이, 하판 바로 아래에 옆으로 세워 담음.
앞뒤 마운트가 배터리 앞뒤를 막고 있으므로 배터리는 "아래로" 빼고 넣음 (스트랩만 풀면 됨, 공구 없음).

부품 (S500_MOUNTS 아래):
  M_CradleRail_L / _R : 배터리 양옆 레일 (같은 부품 2개, 180도 돌려 반대쪽에 씀)
       - 벽: 배터리 옆면 안내 (여유 0.3 mm)
       - 위 턱: 스트랩이 배터리를 위로 당기면 배터리 윗모서리가 이 턱에 닿음 (하판에 닿지 않음)
       - 스트랩 구멍 2개: 20 mm 벨크로가 레일 아래 막대를 감고 배터리 밑을 지나감
       - 봉 클램프 위쪽 조각 2개 (레일과 한 몸): 봉 윗면을 감싸고, 윗면에 M3 인서트
  M_CradleSaddle_xx (4개, 같은 부품) : 봉 클램프 아래쪽 조각. 밑에서 M3 볼트 1개로 조임.
       안쪽 끝이 받침점이 되어 지렛대처럼 봉을 물음 (배터리와 봉 사이 7 mm라 안쪽엔 볼트 자리가 없음).
  M_BatterySpacer : 배터리 위치 블록. 뒤쪽 마운트 멈춤면 리브에 걸쳐 놓으면 배터리가 늘 같은 자리(CG)에 옴.
       두께 = (배터리 뒤끝 X) - (멈춤면 X). 탑재물이 바뀌면 두께만 바꿔 다시 출력.
출력 방향: 레일은 위 턱 면을 베드에 (뒤집어서), 아래 조각은 밑면을 베드에, 위치 블록은 옆면을 베드에. 서포트 없음.
먼저 S500_Base, S500_Payload, S500_RearMount를 실행한 뒤 실행합니다. 좌표/단위는 같음 (+X 기수, +Y 좌측, +Z 위, mm).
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
PART_PREFIXES = ('M_CradleRail', 'M_CradleSaddle', 'M_BatterySpacer')
RESET_PARAMS = False
SHOW_MESSAGE = True

CAD_ROD_Y = 29.5
CAD_ROD_R = 5.01
CAD_HANGER_X_MIN = 59.28      # 봉 고정링 안쪽 끝 |X|
CAD_GEAR_HOLDER_X = (-15.4, 18.4)  # 랜딩기어 고정부 X 범위 (봉이 관통)

PARAMS = [
    ('crd_half_len', '58 mm', 'mm', '레일 반길이 X (봉 고정링 59.3보다 안쪽) [설계값]'),
    ('crd_clr', '0.3 mm', 'mm', '배터리 옆면과 레일 벽 사이 [설계값]'),
    ('crd_wall_t', '2.4 mm', 'mm', '레일 벽 두께 [설계값]'),
    ('crd_wall_h', '28 mm', 'mm', '레일 벽 높이 (윗면부터) [설계값]'),
    ('crd_top_gap', '2 mm', 'mm', '레일 윗면과 하판(PDB) 사이 [설계값]'),
    ('crd_lip_w', '3 mm', 'mm', '배터리 윗모서리를 받치는 턱 폭 [설계값]'),
    ('crd_lip_t', '2 mm', 'mm', '턱 두께 (배터리 윗면 = 하판 - top_gap - lip_t) [설계값]'),
    ('crd_clamp_x', '38 mm', 'mm', '봉 클램프 중심 |X| (랜딩기어 고정부와 암 고정 볼트 머리 X 49.1 사이) [설계값]'),
    ('crd_clamp_len', '18 mm', 'mm', '봉 클램프 길이 X [설계값]'),
    ('crd_flange_y', '45.5 mm', 'mm', '클램프 바깥 끝 |Y| [설계값]'),
    ('crd_bolt_y', '40.5 mm', 'mm', '클램프 볼트 |Y| [설계값]'),
    ('crd_sad_t', '8 mm', 'mm', '아래 조각 두께 (봉 중심 아래) [설계값]'),
    ('crd_sad_y_in', '20.2 mm', 'mm', '아래 조각 안쪽 끝 |Y| (레일 벽과 0.5 mm) [설계값]'),
    ('crd_fulcrum', '2.8 mm', 'mm', '아래 조각 안쪽 받침면 폭 [설계값]'),
    ('crd_relief', '0.8 mm', 'mm', '받침면 바깥쪽 조임 여유 [설계값]'),
    ('crd_groove_clr', '0.15 mm', 'mm', '아래 조각 봉 홈 반지름 여유 [설계값]'),
    ('crd_cap_clr', '0.05 mm', 'mm', '레일 쪽 봉 홈 반지름 여유 [설계값]'),
    ('crd_strap_x', '25 mm', 'mm', '스트랩 중심 |X| (배터리가 어디 있어도 배터리 밑) [설계값]'),
    ('crd_strap_w', '22 mm', 'mm', '스트랩 구멍 길이 X (20 mm 스트랩) [설계값]'),
    ('crd_slot_h', '3.5 mm', 'mm', '스트랩 구멍 높이 [설계값]'),
    ('crd_bar_h', '5 mm', 'mm', '스트랩 구멍 아래 막대 높이 [설계값]'),
    ('sp_w', '24 mm', 'mm', '배터리 위치 블록 폭 Y [설계값]'),
    ('sp_h', '24 mm', 'mm', '배터리 위치 블록 높이 Z [설계값]'),
    ('sp_hook_t', '3 mm', 'mm', '위치 블록 고리 두께 [설계값]'),
    ('sp_min', '2 mm', 'mm', '이보다 얇으면 위치 블록을 만들지 않음 [설계값]'),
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
    return p.value * 10.0 if unit == 'mm' else p.value


def need(design, name, unit):
    p = design.userParameters.itemByName(name)
    if p is None:
        raise RuntimeError('매개변수 없음: ' + name)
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
        B.LOOKS.update({'petg_rail': (225, 120, 35, None), 'petg_saddle': (245, 175, 70, None), 'petg_spacer': (200, 90, 40, None)})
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
            if o.component.name.startswith(PART_PREFIXES):
                o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()

        P = load_own_params(design)
        S = {k: opt(design, k, u, d) for k, u, d in (
            ('ins_d', 'mm', 4.2), ('ins_depth', 'mm', 6.0), ('bolt_d', 'mm', 3.4), ('cbore_d', 'mm', 6.2),
            ('cbore_depth', 'mm', 3.2), ('petg_density', '', 1.27), ('petg_fill', '', 0.8),
            ('rmc_stop_x', 'mm', -112.0), ('rmc_rib_t', 'mm', 4.0), ('rmc_rib_h', 'mm', 8.0), ('rmc_slot_hw', 'mm', 19.0),
            ('fm_saddle', 'mm', 8.0), ('nut_af', 'mm', 5.8), ('nut_depth', 'mm', 2.8))}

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
        bat_l, bat_t, bat_w = need(design, 'bat_l', 'mm'), need(design, 'bat_t', 'mm'), need(design, 'bat_w', 'mm')
        bat_x, bat_gap = need(design, 'bat_x', 'mm'), need(design, 'bat_gap', 'mm')
        m_bat = opt(design, 'm_bat', '', 499.0)

        dz = -B.CAD_FRAME_PLATE_MID_Y
        z_sp = B.CAD_FRAME_ROD_CENTER_Y + dz          # 봉 중심 = 클램프 나눔면
        z_pdb = B.CAD_FRAME_BP_BOTTOM_Y + dz          # 하판 아랫면
        z_bat_top = z_pdb - bat_gap
        z_bat_bot = z_bat_top - bat_w
        L = P['crd_half_len']
        yi = bat_t / 2 + P['crd_clr']
        yo = yi + P['crd_wall_t']
        zt = z_pdb - P['crd_top_gap']
        z_lip = zt - P['crd_lip_t']
        zb = zt - P['crd_wall_h']
        cl = P['crd_clamp_len']
        fy = P['crd_flange_y']
        notes = []
        if abs(z_bat_top - z_lip) > 0.05:
            notes.append('배터리 윗면 Z {:.2f}가 턱 아랫면 Z {:.2f}와 다름 -> bat_gap를 {:.1f} mm로 맞추세요'.format(
                z_bat_top, z_lip, P['crd_top_gap'] + P['crd_lip_t']))
        if L > CAD_HANGER_X_MIN - 1:
            notes.append('레일 끝이 봉 고정링과 1 mm 이내')
        for sx in (1, -1):
            a, b_ = sx * P['crd_clamp_x'] - cl / 2, sx * P['crd_clamp_x'] + cl / 2
            if not (b_ < CAD_GEAR_HOLDER_X[0] - 1 or a > CAD_GEAR_HOLDER_X[1] + 1):
                notes.append('클램프가 랜딩기어 고정부와 겹침: X {:.1f}~{:.1f}'.format(a, b_))
            if max(abs(a), abs(b_)) > CAD_HANGER_X_MIN - 1:
                notes.append('클램프가 봉 고정링과 가까움')
        if P['crd_sad_y_in'] < yo + 0.3:
            notes.append('아래 조각이 레일 벽에 닿음')

        # ---------------- 레일 (s=+1 왼쪽, -1 오른쪽; X 대칭이라 같은 부품) ----------------
        def make_rail(s):
            wall = box((0, s * (yi + yo) / 2, (zt + zb) / 2), (2 * L, yo - yi, zt - zb))
            union(wall, box((0, s * (yi - P['crd_lip_w'] / 2), zt - P['crd_lip_t'] / 2), (2 * L, P['crd_lip_w'], P['crd_lip_t'])))
            for sx in (1, -1):
                fx = sx * P['crd_clamp_x']
                union(wall, box((fx, s * (yo + fy) / 2, (z_sp + zt) / 2), (cl, fy - yo, zt - z_sp)))
            for sx in (1, -1):
                subtract(wall, box((sx * P['crd_strap_x'], s * (yi + yo) / 2, zb + P['crd_bar_h'] + P['crd_slot_h'] / 2),
                                   (P['crd_strap_w'], yo - yi + 2, P['crd_slot_h'])))
                fx = sx * P['crd_clamp_x']
                subtract(wall, cyl((fx - cl / 2 - 1, s * CAD_ROD_Y, z_sp), (fx + cl / 2 + 1, s * CAD_ROD_Y, z_sp), CAD_ROD_R + P['crd_cap_clr']))
                bx, by = fx, s * P['crd_bolt_y']
                subtract(wall, cyl((bx, by, z_sp - 1), (bx, by, zt + 1), S['bolt_d'] / 2))
                subtract(wall, cyl((bx, by, zt - S['ins_depth']), (bx, by, zt + 1), S['ins_d'] / 2))
            return wall

        # ---------------- 아래 조각 ----------------
        def make_saddle(s, sx):
            fx = sx * P['crd_clamp_x']
            y0 = P['crd_sad_y_in']
            sad = box((fx, s * (y0 + fy) / 2, z_sp - P['crd_sad_t'] / 2), (cl, fy - y0, P['crd_sad_t']))
            yr0 = y0 + P['crd_fulcrum']
            subtract(sad, box((fx, s * (yr0 + fy + 1) / 2, z_sp - P['crd_relief'] / 2), (cl + 2, fy + 1 - yr0, P['crd_relief'])))
            subtract(sad, cyl((fx - cl / 2 - 1, s * CAD_ROD_Y, z_sp), (fx + cl / 2 + 1, s * CAD_ROD_Y, z_sp), CAD_ROD_R + P['crd_groove_clr']))
            bx, by = fx, s * P['crd_bolt_y']
            zs0 = z_sp - P['crd_sad_t']
            subtract(sad, cyl((bx, by, zs0 - 1), (bx, by, z_sp + 1), S['bolt_d'] / 2))
            subtract(sad, cyl((bx, by, zs0 - 1), (bx, by, zs0 + S['cbore_depth']), S['cbore_d'] / 2))
            return sad

        # ---------------- 배터리 위치 블록 ----------------
        stop = S['rmc_stop_x']
        rib_top = z_sp - S['fm_saddle'] + S['rmc_rib_h']
        z_rear_top = z_sp - S['fm_saddle']
        t_sp = (bat_x - bat_l / 2) - stop
        spacer = None
        if t_sp >= P['sp_min']:
            ht = P['sp_hook_t']
            zh = rib_top + ht
            hw = P['sp_w'] / 2
            spacer = box((stop + t_sp / 2, 0, zh - P['sp_h'] / 2), (t_sp, 2 * hw, P['sp_h']))
            xb0 = stop - S['rmc_rib_t'] - 0.2 - ht
            union(spacer, box(((xb0 + stop) / 2, 0, rib_top + ht / 2), (stop - xb0, 2 * hw, ht)))
            union(spacer, box((xb0 + ht / 2, 0, ((z_rear_top + 1) + zh) / 2), (ht, 2 * hw, zh - (z_rear_top + 1))))
            if hw > S['rmc_slot_hw'] - 0.5:
                notes.append('위치 블록 폭이 뒤쪽 마운트 통로보다 넓음')
        else:
            notes.append('배터리 뒤끝이 멈춤면에서 {:.1f} mm라 위치 블록 없음'.format(t_sp))

        # ---------------- Fusion에 추가 ----------------
        dens = S['petg_density'] * S['petg_fill']
        made = []
        specs = [('M_CradleRail_L', make_rail(1), 'petg_rail'), ('M_CradleRail_R', make_rail(-1), 'petg_rail')]
        for s, tag in ((1, 'L'), (-1, 'R')):
            for sx, ft in ((1, 'F'), (-1, 'R')):
                specs.append(('M_CradleSaddle_' + tag + ft, make_saddle(s, sx), 'petg_saddle'))
        if spacer is not None:
            specs.append(('M_BatterySpacer', spacer, 'petg_spacer'))
        for cname, body_t, look in specs:
            mass = body_t.volume * dens
            occ_px, items = B.add_dummy_component(design, mounts, cname, [part(cname[2:], body_t, look, 'm_' + cname, mass)])
            bdy = items[0][0]
            B.apply_group_mass(app, design, 'm_' + cname, [bdy], mass)
            B.set_look(app, design, bdy, look)
            bb = bdy.boundingBox
            made.append({'name': cname, 'body': bdy, 'mass_g': round(bdy.physicalProperties.mass * 1000, 1),
                         'size_mm': [round((bb.maxPoint.x - bb.minPoint.x) * 10, 1), round((bb.maxPoint.y - bb.minPoint.y) * 10, 1),
                                     round((bb.maxPoint.z - bb.minPoint.z) * 10, 1)]})
        mine = set(m['name'] for m in made)

        # ---------------- 간섭 / 시야 ----------------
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
            if c.component.name not in mine:
                ents.append(c)
        ents += [m['body'] for m in made]
        raw = B.check_interference(design, ents, B.entity_label)
        physical, fov_block, expected, errs = [], [], [], []
        for r_ in raw:
            if 'error' in r_:
                errs.append(r_['error'])
                continue
            a, b_ = r_['a'], r_['b']
            ina = [n for n in mine if n in a]
            inb = [n for n in mine if n in b_]
            if not ina and not inb:
                continue
            me = (ina or inb)[0]
            other = b_ if ina else a
            if me == 'M_BatterySpacer' and 'KeepOut_BatterySlide' in other:
                expected.append('위치 블록 <-> 배터리 이동 범위 (의도한 멈춤)')
            elif 'S500_FOV' in other:
                fov_block.append({'part': me, 'with': other.split('/')[-1], 'volume_mm3': r_['volume_mm3']})
            else:
                physical.append({'part': me, 'with': other, 'volume_mm3': r_['volume_mm3']})

        # ---------------- STL (같은 부품은 하나만) ----------------
        stl_dir = os.path.join(OUT_DIR, 'stl')
        os.makedirs(stl_dir, exist_ok=True)
        stl_files = []
        em = design.exportManager
        for m in made:
            if m['name'] in ('M_CradleRail_L', 'M_CradleSaddle_LF', 'M_BatterySpacer'):
                try:
                    fname = {'M_CradleRail_L': 'M_CradleRail_x2.stl', 'M_CradleSaddle_LF': 'M_CradleSaddle_x4.stl',
                             'M_BatterySpacer': 'M_BatterySpacer_{:.1f}mm.stl'.format(t_sp)}[m['name']]
                    o_ = em.createSTLExportOptions(m['body'], os.path.join(stl_dir, fname))
                    o_.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
                    em.execute(o_)
                    stl_files.append(fname)
                except Exception:
                    B.log('STL 내보내기 실패: ' + m['name'])

        # ---------------- 전체 질량/CG ----------------
        mounts_occ = mounts
        tm = mx_ = my_ = mz_ = 0.0
        for nm in ('S500_BASE', 'S500_PAYLOAD', ROOT_NAME):
            o = occs.get(nm) if nm != ROOT_NAME else mounts_occ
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
        seat = z_sp - P['crd_sad_t'] + S['cbore_depth']
        bolt_len = [round((zt - S['ins_depth'] + 4) - seat, 1), round((z_pdb - 1) - seat, 1)]

        # ---------------- 화면 ----------------
        vp = app.activeViewport
        try:
            vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
        except Exception:
            pass

        def shot(name, tgt, d, ext):
            for _ in range(2):
                cam = vp.camera
                cam.isSmoothTransition = False
                cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
                t = adsk.core.Point3D.create(tgt[0] / 10, tgt[1] / 10, tgt[2] / 10)
                v = adsk.core.Vector3D.create(*d)
                v.normalize()
                v.scaleBy(120.0)
                cam.target = t
                cam.eye = adsk.core.Point3D.create(t.x + v.x, t.y + v.y, t.z + v.z)
                cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
                cam.isFitView = False
                cam.viewExtents = ext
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
        shots.append(shot('cradle_installed_under', (-10, 0, -45), (0.55, -0.85, -0.75), 24))
        shots.append(shot('cradle_installed_side', (-10, 0, -40), (0.03, -1, 0.02), 30))
        # 부품만 (배터리와 함께)
        state = {}
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            state[o.component.name] = o.isLightBulbOn
        hidden = []
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            if o.component.name in ('S500_PAYLOAD', 'S500_FOV'):
                o.isLightBulbOn = False
        base = occs['S500_BASE']
        for i in range(base.childOccurrences.count):
            c = base.childOccurrences.item(i)
            nm = c.component.name
            if nm == 'B_Battery':
                continue
            if nm == 'B_Frame_CAD' and c.childOccurrences.count:
                asm_ = c.childOccurrences.item(0)       # 프레임에서 배터리 봉 2개만 남김
                for j in range(asm_.childOccurrences.count):
                    cc = asm_.childOccurrences.item(j)
                    if not cc.name.startswith('CARBON-FIBER-TUBE') and cc.isLightBulbOn:
                        cc.isLightBulbOn = False
                        hidden.append(cc)
                continue
            if c.isLightBulbOn:
                c.isLightBulbOn = False
                hidden.append(c)
        for i in range(mounts.childOccurrences.count):
            c = mounts.childOccurrences.item(i)
            if c.component.name not in mine and c.isLightBulbOn:
                c.isLightBulbOn = False
                hidden.append(c)
        shots.append(shot('cradle_parts_iso', (-15, 0, -30), (1, -1.3, 0.8), 17))
        shots.append(shot('cradle_parts_section', (0, 0, -30), (1, 0, 0), 10))
        for c in hidden:
            c.isLightBulbOn = True
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            if o.component.name in state:
                o.isLightBulbOn = state[o.component.name]
        vp.fit()

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'parts': {m['name']: {'mass_g': m['mass_g'], 'size_mm': m['size_mm']} for m in made},
            'cradle_mass_g': round(sum(m['mass_g'] for m in made), 1),
            'levels_mm': {'pdb_bottom': round(z_pdb, 2), 'rail_top': round(zt, 2), 'lip_bottom': round(z_lip, 2),
                          'battery_top': round(z_bat_top, 2), 'battery_bottom': round(z_bat_bot, 2), 'rail_bottom': round(zb, 2),
                          'strap_slot_z': [round(zb + P['crd_bar_h'], 2), round(zb + P['crd_bar_h'] + P['crd_slot_h'], 2)],
                          'rail_inner_y': round(yi, 2)},
            'clamps': [[round(sx * P['crd_clamp_x'], 1), round(s * P['crd_bolt_y'], 1)] for s in (1, -1) for sx in (1, -1)],
            'bolt_length_ok_mm': bolt_len,
            'spacer': {'thickness_mm': round(t_sp, 1), 'battery_rear_x': round(bat_x - bat_l / 2, 1), 'stop_x': stop},
            'battery': {'bat_x_now': round(bat_x, 1), 'bat_x_for_cg_x_zero': round(bat_x_zero, 1),
                        'spacer_for_cg_zero_mm': round((bat_x_zero - bat_l / 2) - stop, 1)},
            'total_with_mounts': {'mass_g': round(tm, 1), 'cg_mm': [round(v, 2) for v in cg]},
            'physical_interference': physical,
            'fov_blocked_by_cradle': fov_block,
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
        if SHOW_MESSAGE:
            ui.messageBox('배터리 받침 생성 완료\n{} g, 물리 간섭 {}건, 시야 가림 {}건\n결과: {}'.format(
                report['cradle_mass_g'], len(physical), len(fov_block), OUT_DIR), 'S500_BatteryCradle')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_BatteryCradle')
        if not SHOW_MESSAGE:
            raise
