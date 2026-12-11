# -*- coding: utf-8 -*-
"""
S500 기본 드론 모델 (사양서 8장 2단계: 기준 모델) - Holybro 공식 CAD 사용 버전

공식 CAD (cad 폴더, docs.holybro.com 에서 받은 STEP):
  frame  : S500-C1_ASM.step          프레임(상판/하판/암/랜딩기어/배터리 봉/배터리 판/전원 PCB)
  fc     : Pixhawk6C-3D-CAD.stp      Pixhawk 6C
  pwm    : EXT-8P-V5.STEP            Pixhawk 좌우 PWM 어댑터 2개
  gps    : GPS-M8N-M9N-M10-full_asm  M10 GPS 본체
공식 CAD가 없어 단순 형상(더미)으로 두는 것: 모터, 프롭 회전 원판, GPS 마스트,
  텔레메트리 안테나, 배터리.

좌표계 (사양서 2장):
  원점 = 상판과 하판 사이 중간 높이의 프레임 중심
  +X = 기수(전방) = Pixhawk 화살표 방향 = GPS 마스트가 있는 쪽(하판의 슬롯 연장부)
  +Y = 좌측, +Z = 위, 단위 mm

치수/질량은 Fusion 사용자 매개변수입니다. 바꾼 뒤 스크립트를 다시 실행하면
S500_BASE 컴포넌트를 지우고 새로 만듭니다. 이미 있는 값은 유지합니다 (RESET_PARAMS=True 이면 초기화).
실행 결과(스크린샷, 질량/CG 보고서, 간섭 목록)는 이 폴더 안의 output 폴더에 저장됩니다.
"""

import adsk.core
import adsk.fusion
import traceback
import math
import os
import json
import datetime

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
OUT_DIR = os.path.join(SCRIPT_DIR, 'output')
CAD_DIR = os.path.join(SCRIPT_DIR, 'cad')
ROOT_NAME = 'S500_BASE'
RESET_PARAMS = False
SHOW_MESSAGE = True

CAD_FILES = {
    'frame': os.path.join('frame', 'S500-C1_ASM.step'),
    'fc': os.path.join('fc', 'Pixhawk6C-3D-CAD.stp'),
    'pwm': os.path.join('pwm', 'EXT-8P-V5.STEP'),
    'gps': os.path.join('gps', 'GPS-M8N-M9N-M10-full_asm.stp'),
}

# 공식 CAD에서 측정한 값 (각 STEP 파일 자체 좌표, mm). 프레임/FC/GPS 파일은 Y가 위.
CAD_FRAME_PLATE_MID_Y = 9.07      # 하판 윗면(0.11)과 상판 아랫면(18.03)의 중간
CAD_FRAME_MOTOR_XZ = 171.8        # 모터 중심 |X| = |Z| (휠베이스 486 mm)
CAD_FRAME_MOTOR_SEAT_Y = 32.48    # 모터 받침면 높이
CAD_FRAME_BAT_PAD_BOTTOM_Y = -50.52
CAD_FRAME_GROUND_Y = -174.78
CAD_FRAME_BP_TOP_Y = 0.11
CAD_FRAME_BP_BOTTOM_Y = -2.01
CAD_FRAME_ROD_CENTER_Y = -15.0
CAD_FRAME_TP_TOP_Y = 19.65
CAD_FC_BOTTOM_Y = -5.9
CAD_PWM_CENTER_XY = (0.0, -5.25)  # PWM 파일은 Z가 위, +Y 면에 PWM IN 커넥터
CAD_PWM_BOTTOM_Z = -3.0
CAD_GPS_BOTTOM_Y = -6.0           # GPS 파일 +Z 쪽에 PCB 탭(케이블) -> 후방으로 돌림
# Holybro AIR2216II 모터 STEP: 축이 파일 X, 장착면(밑면) X=1186.2, 위(프롭 쪽) X=1143.16, 축 중심 Y=732.08, Z=0
CAD_MOTOR_BASE_X = 1186.2
CAD_MOTOR_AXIS_Y = 732.08
CAD_FILES['motor'] = os.path.join('motor_2216', 'AIR2216II_Motor_3D.STEP')

# ---------------------------------------------------------------------------
# 사용자 매개변수: (이름, 기본값, 단위, 설명). 단위 ''는 질량(g).
# ---------------------------------------------------------------------------
PARAMS = [
    # --- 비행 제어 / 통신 배치 ---
    ('fc_x', '0 mm', 'mm', 'Pixhawk 중심 X [사진 추정]'),
    ('fc_pad', '2 mm', 'mm', 'Pixhawk 아래 양면테이프 두께 [추정]'),
    ('pwm_x', '-6 mm', 'mm', 'PWM 어댑터 중심 X [사진 추정]'),
    ('pwm_y', '46 mm', 'mm', 'PWM 어댑터 중심 ±Y [사진 추정]'),
    ('tel_x', '8 mm', 'mm', '텔레메트리 안테나 뿌리 X, 좌측 [사진 추정]'),
    # --- GPS ---
    ('gps_x', '82 mm', 'mm', 'GPS 마스트 X, 하판 전방 연장부 [사진 추정]'),
    ('gps_y', '0 mm', 'mm', 'GPS 마스트 Y [사진 추정]'),
    ('gps_mast_h', '100 mm', 'mm', '하판 윗면에서 GPS 아랫면까지 [임시값, 사진 추정, 실측 권장]'),
    ('gps_mast_d', '10 mm', 'mm', 'GPS 마스트 파이프 지름 [추정]'),
    # --- 추진계 (공식 CAD 없음) ---
    ('motor_d', '27.5 mm', 'mm', 'SunnySky X2212 외경 [공개값]'),
    ('motor_h', '30 mm', 'mm', 'SunnySky X2212 높이 [공개값]'),
    ('adapter_d', '8 mm', 'mm', '프롭 어댑터 지름 [추정]'),
    ('adapter_h', '14 mm', 'mm', '프롭 어댑터 높이 [사진 추정]'),
    ('prop_d', '254 mm', 'mm', '프롭 지름, 10인치 [사진 기준]'),
    ('prop_above', '6 mm', 'mm', '모터 윗면에서 프롭 회전면까지 [추정]'),
    # --- 배터리: Poly-Tronics 4S 5200mAh, 봉 사이에 옆으로 세워 끼움 ---
    ('bat_l', '153 mm', 'mm', '배터리 길이 [공개값 Poly-Tronics PT-B5200N]'),
    ('bat_w', '44 mm', 'mm', '배터리 폭, 세워서 높이 방향 [공개값]'),
    ('bat_t', '34 mm', 'mm', '배터리 두께, 세워서 좌우 방향 [공개값]'),
    ('bat_gap', '4 mm', 'mm', '하판 아랫면과 배터리 윗면 사이 (받침 턱 2 + 여유 2) [설계값]'),
    ('bat_x', '0 mm', 'mm', '배터리 X 위치 (CG 조정용 슬라이드)'),
    # --- 질량 (g) ---
    ('m_top_plate', '20', '', '상판 질량 g [추정]'),
    ('m_pdb', '60', '', '하판(PDB) 질량 g [추정]'),
    ('m_arm', '60', '', '암 1개 질량 g, ESC 포함 [추정]'),
    ('m_gear_side', '50', '', '랜딩기어 한쪽 질량 g [추정]'),
    ('m_rod', '12', '', '배터리 봉 1개 질량 g, 고정링 포함 [추정]'),
    ('m_cradle', '25', '', '임시 배터리 받침 질량 g, cradle_real=0일 때만 [임시값]'),
    ('cradle_real', '1', '', '1이면 실제 배터리 받침(S500_BatteryCradle) 사용, 임시 받침은 만들지 않음'),
    ('m_misc', '60', '', '전원 PCB, 배선, 수신기 등 기타 질량 g [추정]'),
    ('m_tel', '25', '', '텔레메트리 무선기+안테나 질량 g [추정]'),
    ('m_motor', '57', '', '모터 1개 질량 g, 어댑터 포함 [공개값]'),
    ('m_prop', '13', '', '프롭 1개 질량 g [추정]'),
    ('m_fc', '59.3', '', 'Pixhawk 6C 질량 g [공개값]'),
    ('m_pwm', '15', '', 'PWM 어댑터 1개 질량 g [추정]'),
    ('m_gps', '32', '', 'Holybro M10 질량 g [공개값]'),
    ('m_gps_mast', '25', '', 'GPS 마스트+받침 질량 g [추정]'),
    ('m_bat', '499', '', '배터리 질량 g [공개값 Poly-Tronics 4S 5200]'),
]

# 이전 더미 버전에서 만들었지만 이제 공식 CAD로 대체된 매개변수 (있으면 삭제)
OBSOLETE_PARAMS = [
    'wheelbase', 'arm_h', 'arm_w', 'arm_r0', 'mount_d', 'mount_t', 'plate_t', 'top_w', 'pdb_w',
    'pdb_front', 'pdb_rear', 'pdb_ext_w', 'gear_h', 'gear_x', 'gear_y', 'gear_pole_d', 'skid_d',
    'skid_len', 'foam_d', 'rod_d', 'rod_len', 'rod_y', 'rod_drop', 'tray_l', 'tray_w', 'tray_t',
    'tray_gap', 'fc_l', 'fc_w', 'fc_h', 'pwm_l', 'pwm_w', 'pwm_h', 'gps_d', 'gps_h',
    'bat_h', 'm_tray',
]

# 봉 사이 배터리 방식에서 쓰지 않는 기존 배터리 판/다리 (프레임 CAD에서 삭제)
REMOVED_FRAME_PARTS = ('PYLONS', 'BATTERY-MOUNTING-BOARD', 'BATTERY-PAD', 'M2-5-GB819')

# 모양(색): key -> (R, G, B, 불투명도 또는 None)
LOOKS = {
    'frame':   (40, 40, 44, None),
    'pcb':     (55, 50, 32, None),
    'carbon':  (50, 50, 55, None),
    'foam':    (35, 35, 35, None),
    'foam_red': (150, 35, 35, None),
    'screw':   (150, 150, 155, None),
    'motor':   (95, 95, 105, None),
    'prop':    (150, 160, 175, 0.25),
    'fc':      (30, 30, 32, None),
    'pwm':     (30, 30, 32, None),
    'radio':   (60, 60, 65, None),
    'gps':     (28, 28, 28, None),
    'battery': (220, 170, 40, None),
    'board':   (80, 110, 140, None),
}

ARMS = [('FL', 45.0), ('RL', 135.0), ('RR', 225.0), ('FR', 315.0)]

_log = []


def log(msg):
    _log.append(str(msg))


# ---------------------------------------------------------------------------
# 기하 도우미 (입력 mm, Fusion 내부 cm)
# ---------------------------------------------------------------------------
def pt(x, y, z):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def vec(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def tbm():
    return adsk.fusion.TemporaryBRepManager.get()


def box(c, size, ldir=(1, 0, 0), wdir=(0, 1, 0)):
    obb = adsk.core.OrientedBoundingBox3D.create(
        pt(*c), vec(*ldir), vec(*wdir), size[0] / 10.0, size[1] / 10.0, size[2] / 10.0)
    return tbm().createBox(obb)


def cyl(p1, p2, r):
    return tbm().createCylinderOrCone(pt(*p1), r / 10.0, pt(*p2), r / 10.0)


def union(a, *others):
    for o in others:
        tbm().booleanOperation(a, o, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a


def subtract(a, tool):
    tbm().booleanOperation(a, tool, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a


def matrix(origin_mm, xa, ya, za):
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(pt(*origin_mm), vec(*xa), vec(*ya), vec(*za))
    return m


def part(name, body, look, mkey, mass_g):
    return {'name': name, 'body': body, 'look': look, 'mkey': mkey, 'mass': float(mass_g)}


def walk_bodies(occ, out):
    for i in range(occ.bRepBodies.count):
        out.append(occ.bRepBodies.item(i))
    for i in range(occ.childOccurrences.count):
        walk_bodies(occ.childOccurrences.item(i), out)
    return out


# ---------------------------------------------------------------------------
# 매개변수
# ---------------------------------------------------------------------------
def load_params(design):
    ups = design.userParameters
    for name in OBSOLETE_PARAMS:
        p = ups.itemByName(name)
        if p is not None:
            try:
                p.deleteMe()
            except Exception:
                log('매개변수 삭제 실패: ' + name)
    vals = {}
    for name, expr, unit, comment in PARAMS:
        p = ups.itemByName(name)
        if p is None:
            p = ups.add(name, adsk.core.ValueInput.createByString(expr), unit, comment)
        elif RESET_PARAMS:
            p.expression = expr
            p.comment = comment
        v = p.value
        if unit == 'mm':
            v = v * 10.0
        vals[name] = v
    return vals


# ---------------------------------------------------------------------------
# 재질 / 모양
# ---------------------------------------------------------------------------
_base_material = None
_base_appearance = None


def base_material(app, design):
    global _base_material
    if _base_material is not None:
        return _base_material
    libs = app.materialLibraries
    for cand in ('ABS Plastic', 'Plastic', 'Nylon 6/6', 'Steel'):
        for i in range(libs.count):
            try:
                m = libs.item(i).materials.itemByName(cand)
            except Exception:
                m = None
            if m:
                _base_material = m
                return m
    for i in range(libs.count):
        try:
            if libs.item(i).materials.count > 0:
                _base_material = libs.item(i).materials.item(0)
                return _base_material
        except Exception:
            pass
    if design.materials.count > 0:
        _base_material = design.materials.item(0)
    return _base_material


def base_appearance(app, design):
    global _base_appearance
    if _base_appearance is not None:
        return _base_appearance
    libs = app.materialLibraries
    for cand in ('Plastic - Matte (Black)', 'Plastic - Glossy (Black)', 'Paint - Enamel Glossy (Black)',
                 'ABS (Black)', 'Plastic - Matte (White)'):
        for i in range(libs.count):
            try:
                a = libs.item(i).appearances.itemByName(cand)
            except Exception:
                a = None
            if a:
                _base_appearance = a
                return a
    for i in range(libs.count):
        try:
            apps = libs.item(i).appearances
            for j in range(min(apps.count, 400)):
                a = apps.item(j)
                if a.name.startswith('Plastic'):
                    _base_appearance = a
                    return a
        except Exception:
            pass
    if design.appearances.count > 0:
        _base_appearance = design.appearances.item(0)
    return _base_appearance


def density_prop(mat):
    props = mat.materialProperties
    p = None
    try:
        p = props.itemById('structural_Density')
    except Exception:
        p = None
    if p is None:
        for i in range(props.count):
            q = props.item(i)
            if 'ensity' in q.name:
                p = q
                break
    return adsk.core.FloatProperty.cast(p) if p else None


_mat_cache = {}


def get_material(app, design, key):
    """이름이 'DM_'+key 인 디자인 재질 (중복이 있으면 첫 번째). 한 번 실행 안에서는 같은 객체를 씀."""
    name = 'DM_' + key
    if name in _mat_cache:
        return _mat_cache[name]
    m = None
    for i in range(design.materials.count):
        if design.materials.item(i).name == name:
            m = design.materials.item(i)
            break
    if m is None:
        m = design.materials.addByCopy(base_material(app, design), name)
    _mat_cache[name] = m
    return m


def set_color(appearance, rgb):
    props = appearance.appearanceProperties
    target = None
    for pid in ('opaque_albedo', 'generic_diffuse', 'layered_diffuse', 'metal_f0'):
        try:
            p = props.itemById(pid)
        except Exception:
            p = None
        if p:
            target = adsk.core.ColorProperty.cast(p)
            if target:
                break
    if target is None:
        for i in range(props.count):
            c = adsk.core.ColorProperty.cast(props.item(i))
            if c:
                target = c
                break
    if target is None:
        return False
    target.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
    return True


_app_cache = {}


def get_appearance(app, design, key):
    if key in _app_cache:
        return _app_cache[key]
    name = 'DA_' + key
    a = design.appearances.itemByName(name)
    if a is None:
        a = design.appearances.addByCopy(base_appearance(app, design), name)
    r, g, b, _ = LOOKS[key]
    try:
        if not set_color(a, (r, g, b)):
            log('색 지정 실패: ' + name)
    except Exception:
        log('색 지정 예외: ' + name + ' ' + traceback.format_exc().splitlines()[-1])
    _app_cache[key] = a
    return a


def unit_factor(units):
    u = (units or '').replace(' ', '').lower()
    if u in ('kg/cm^3', 'kg/cm3', 'kilogrampercubiccentimeter'):
        return 1.0
    if u in ('g/cm^3', 'g/cm3', 'grampercubiccentimeter'):
        return 1000.0
    if u in ('kg/m^3', 'kg/m3', 'kilogrampercubicmeter'):
        return 1.0e6
    log('알 수 없는 밀도 단위: ' + repr(units))
    return 1.0


_unit_seen = {}


def apply_group_mass(app, design, mkey, bodies, mass_g):
    """bodies 전체 질량이 mass_g가 되도록 하나의 재질 밀도를 맞춤. 실제 Fusion 질량(g) 반환."""
    target = mass_g / 1000.0
    vol = sum(b.physicalProperties.volume for b in bodies)
    if vol <= 0:
        log('부피 0: ' + mkey)
        return 0.0
    # 베이스 피처 안에서 이미 지정된 재질이 있으면 그 재질의 밀도를 고침 (재계산 후에도 유지됨)
    mat = None
    try:
        if bodies[0].material and bodies[0].material.name == 'DM_' + mkey:
            mat = bodies[0].material
    except Exception:
        mat = None
    if mat is None:
        mat = get_material(app, design, mkey)
    for b in bodies:
        try:
            if b.material is None or b.material.name != mat.name:
                b.material = mat
        except Exception:
            log('재질 지정 실패: ' + mkey + '/' + b.name)
    dp = density_prop(mat)
    if dp is not None and 'density_units' not in _unit_seen:
        _unit_seen['density_units'] = dp.units
        log('밀도 단위: ' + repr(dp.units))
    if dp is None:
        log('밀도 속성 없음: ' + mkey)
    else:
        try:
            val = target / vol * unit_factor(dp.units)
            dp.value = val
            m1 = sum(b.physicalProperties.mass for b in bodies)
            if m1 > 0 and abs(m1 / target - 1.0) > 0.005:
                dp.value = val * target / m1
        except Exception:
            log('밀도 설정 실패: ' + mkey + ' ' + traceback.format_exc().splitlines()[-1])
    return sum(b.physicalProperties.mass for b in bodies) * 1000.0


def set_look(app, design, body, key):
    try:
        body.appearance = get_appearance(app, design, key)
    except Exception:
        log('모양 지정 실패: ' + body.name)
    op = LOOKS[key][3]
    if op is not None:
        try:
            body.opacity = op
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 컴포넌트
# ---------------------------------------------------------------------------
_density_set = set()


def prepare_material(app, design, mkey, mass_g, volume_cm3):
    """바디 생성 전에 목표 질량에 맞춘 밀도의 재질을 준비 (재계산 후에도 유지되도록 베이스 피처 안에서 지정)."""
    mat = get_material(app, design, mkey)
    if mkey not in _density_set and volume_cm3 > 0:
        dp = density_prop(mat)
        if dp is not None:
            try:
                dp.value = (mass_g / 1000.0) / volume_cm3 * unit_factor(dp.units)
                _density_set.add(mkey)
            except Exception:
                log('밀도 사전 설정 실패: ' + mkey)
    return mat


def add_dummy_component(design, parent_occ, name, parts):
    app = adsk.core.Application.get()
    occ = parent_occ.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    if design.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
        for p in parts:
            vol = 0.0
            try:
                vol = p['body'].volume
            except Exception:
                pass
            b = comp.bRepBodies.add(p['body'], bf)
            if b:
                b.name = p['name']
                try:
                    b.material = prepare_material(app, design, p['mkey'], p['mass'], vol)
                except Exception:
                    log('재질(편집 중) 지정 실패: ' + p['name'])
                try:
                    b.appearance = get_appearance(app, design, p['look'])
                    op = LOOKS[p['look']][3]
                    if op is not None:
                        b.opacity = op
                except Exception:
                    pass
        bf.finishEdit()
        try:
            bf.name = name + '_dummy'
        except Exception:
            pass
    else:
        for p in parts:
            b = comp.bRepBodies.add(p['body'])
            if b:
                b.name = p['name']
    occ_proxy = occ.createForAssemblyContext(parent_occ)
    result = []
    for i, p in enumerate(parts):
        b = comp.bRepBodies.itemByName(p['name'])
        if b is None and i < comp.bRepBodies.count:
            b = comp.bRepBodies.item(i)
        if b is None:
            log('바디 생성 실패: ' + name + '/' + p['name'])
            continue
        result.append((b.createForAssemblyContext(occ_proxy), p))
    return occ_proxy, result


def import_step(app, parent_occ, name, key, m):
    path = os.path.join(CAD_DIR, CAD_FILES[key])
    if not os.path.exists(path):
        raise RuntimeError('CAD 파일 없음: ' + path)
    occ = parent_occ.component.occurrences.addNewComponent(m)
    occ.component.name = name
    opts = app.importManager.createSTEPImportOptions(path)
    opts.isViewFit = False
    app.importManager.importToTarget2(opts, occ.component)
    return occ, occ.createForAssemblyContext(parent_occ)


# Y가 위인 STEP -> 우리 좌표 (+X 그대로, CAD +Y -> +Z, CAD +Z -> -Y)
YUP_AXES = ((1, 0, 0), (0, 0, 1), (0, -1, 0))


def frame_group(occ_name):
    n = occ_name.upper()
    if n.startswith('ARM-S500_ASM'):
        return 'arm'
    if n.startswith('BOTTOM-PLATE'):
        return 'pdb'
    if n.startswith('TOP-PLATE'):
        return 'top_plate'
    if n.startswith('LANDING-GEAR'):
        return 'gear'
    if n.startswith('CARBON-FIBER-TUBE') or n.startswith('HANGER'):
        return 'rods'
    if n.startswith('PYLONS') or n.startswith('BATTERY') or n.startswith('M2-5-GB819'):
        return 'tray'
    return 'misc'


def frame_look(group, leaf_name):
    n = leaf_name.upper()
    if n.startswith('GB70') or n.startswith('LM-M3-DING') or n.startswith('M2-5'):
        return 'screw'
    if 'EVA' in n:
        return 'foam'
    if 'TUBE' in n or n.startswith('GUAN') or n.startswith('JIA-GUAN'):
        return 'carbon'
    if group in ('pdb', 'top_plate') or n.startswith('PCB'):
        return 'pcb'
    if n.startswith('BATTERY-PAD'):
        return 'foam'
    if n.startswith('BATTERY-MOUNTING'):
        return 'carbon'
    if n.startswith('HUAN'):
        return 'foam'
    return 'frame'


# ---------------------------------------------------------------------------
# 화면 캡처 / 간섭
# ---------------------------------------------------------------------------
def capture(app, z_center_cm):
    vp = app.activeViewport
    try:
        vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
    except Exception:
        pass
    views = [
        ('iso', (1, 1, 0.8), (0, 0, 1)),
        ('iso_rear', (-1, -1, 0.8), (0, 0, 1)),
        ('front', (1, 0, 0), (0, 0, 1)),
        ('right', (0, -1, 0), (0, 0, 1)),
        ('top', (0, 0, 1), (1, 0, 0)),
        ('bottom', (0, 0, -1), (1, 0, 0)),
    ]
    files = []
    for name, d, up in views:
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
        tgt = adsk.core.Point3D.create(0, 0, z_center_cm)
        v = adsk.core.Vector3D.create(*d)
        v.normalize()
        v.scaleBy(150.0)
        cam.target = tgt
        cam.eye = adsk.core.Point3D.create(tgt.x + v.x, tgt.y + v.y, tgt.z + v.z)
        cam.upVector = adsk.core.Vector3D.create(*up)
        cam.isFitView = True
        vp.camera = cam
        adsk.doEvents()
        vp.refresh()
        path = os.path.join(OUT_DIR, 'view_' + name + '.png')
        ok = vp.saveAsImageFile(path, 1600, 1200)
        files.append(os.path.basename(path) + ('' if ok else ' (저장 실패)'))
    cam = vp.camera
    cam.isSmoothTransition = False
    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    cam.target = adsk.core.Point3D.create(0, 0, z_center_cm)
    cam.eye = adsk.core.Point3D.create(100, 100, z_center_cm + 80)
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    cam.isFitView = True
    vp.camera = cam
    vp.refresh()
    return files


def check_interference(design, entities, label_of):
    try:
        coll = adsk.core.ObjectCollection.create()
        for e in entities:
            coll.add(e)
        inp = design.createInterferenceInput(coll)
        try:
            inp.areCoincidentFacesIncluded = False
        except Exception:
            pass
        res = design.analyzeInterference(inp)
        out = []
        for i in range(res.count):
            r = res.item(i)
            vol = 0.0
            try:
                vol = r.interferenceBody.volume * 1000.0
            except Exception:
                pass
            out.append({'a': label_of(r.entityOne), 'b': label_of(r.entityTwo), 'volume_mm3': round(vol, 1)})
        return out
    except Exception:
        return [{'error': traceback.format_exc().splitlines()[-1]}]


def entity_label(e):
    try:
        b = adsk.fusion.BRepBody.cast(e)
        if b:
            ctx = b.assemblyContext
            if ctx is not None:
                return ctx.fullPathName + '/' + b.name
            return b.parentComponent.name + '/' + b.name
        o = adsk.fusion.Occurrence.cast(e)
        if o:
            return o.fullPathName
    except Exception:
        pass
    return str(e)


# ---------------------------------------------------------------------------
# 메인
# ---------------------------------------------------------------------------
def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None:
            app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
            design = adsk.fusion.Design.cast(app.activeProduct)
        try:
            design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        except Exception:
            pass
        try:
            if design.designIntent == adsk.fusion.DesignIntentTypes.PartDesignIntentType:
                design.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
        except Exception:
            log('designIntent 변경 실패: ' + traceback.format_exc().splitlines()[-1])

        P = load_params(design)
        root = design.rootComponent
        for occ in [root.occurrences.item(i) for i in range(root.occurrences.count)]:
            if occ.component.name in (ROOT_NAME, 'CAD_PROBE'):
                occ.deleteMe()

        top_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        top_occ.component.name = ROOT_NAME

        # ---- 높이 기준 (우리 좌표, mm) ----
        dz = -CAD_FRAME_PLATE_MID_Y
        z_bp_top = CAD_FRAME_BP_TOP_Y + dz
        z_tp_top = CAD_FRAME_TP_TOP_Y + dz
        z_seat = CAD_FRAME_MOTOR_SEAT_Y + dz
        z_ground = CAD_FRAME_GROUND_Y + dz
        z_pad = CAD_FRAME_BAT_PAD_BOTTOM_Y + dz
        R = CAD_FRAME_MOTOR_XZ

        # ---- 공식 CAD 불러오기 ----
        cad_bodies = []   # (body_proxy, group, look)
        f_occ, f_px = import_step(app, top_occ, 'B_Frame_CAD', 'frame', matrix((0, 0, dz), *YUP_AXES))
        asm = f_px.childOccurrences.item(0)
        removed = [asm.childOccurrences.item(i) for i in range(asm.childOccurrences.count)
                   if asm.childOccurrences.item(i).name.upper().startswith(REMOVED_FRAME_PARTS)]
        for o in removed:
            try:
                o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()
            except Exception:
                log('기존 배터리 판 삭제 실패: ' + o.name)
        asm = f_px.childOccurrences.item(0)
        groups = {}
        for i in range(asm.childOccurrences.count):
            sub = asm.childOccurrences.item(i)
            grp = frame_group(sub.name)
            if grp == 'arm':
                grp = 'arm_' + str(len([k for k in groups if k.startswith('arm_')]) + 1)
            for b in walk_bodies(sub, []):
                leaf = b.assemblyContext.name if b.assemblyContext else sub.name
                groups.setdefault(grp, []).append(b)
                cad_bodies.append((b, grp, frame_look(grp.split('_')[0] if grp.startswith('arm') else grp, leaf)))

        z_fc0 = z_tp_top + P['fc_pad']
        fc_occ, fc_px = import_step(app, top_occ, 'B_FC_Pixhawk6C', 'fc',
                                    matrix((P['fc_x'], 0, z_fc0 - CAD_FC_BOTTOM_Y), *YUP_AXES))
        fc_b = walk_bodies(fc_px, [])
        for b in fc_b:
            cad_bodies.append((b, 'fc', 'fc'))

        pwm_axes = ((0, -1, 0), (1, 0, 0), (0, 0, 1))  # CAD +Y(PWM IN) -> 전방
        cxy = CAD_PWM_CENTER_XY
        pwm_occs = []
        pwm_l, pwm_lpx = import_step(app, top_occ, 'B_PWM_L', 'pwm',
                                     matrix((P['pwm_x'] - cxy[1], P['pwm_y'] + cxy[0], z_tp_top - CAD_PWM_BOTTOM_Z), *pwm_axes))
        pwm_occs.append(pwm_lpx)
        pwm_r = top_occ.component.occurrences.addExistingComponent(
            pwm_l.component, matrix((P['pwm_x'] - cxy[1], -P['pwm_y'] + cxy[0], z_tp_top - CAD_PWM_BOTTOM_Z), *pwm_axes))
        pwm_occs.append(pwm_r.createForAssemblyContext(top_occ))
        pwm_b = []
        for o in pwm_occs:
            pwm_b.extend(walk_bodies(o, []))
        for b in pwm_b:
            cad_bodies.append((b, 'pwm', 'pwm'))

        z_gps0 = z_bp_top + P['gps_mast_h']
        gps_axes = ((0, -1, 0), (0, 0, 1), (-1, 0, 0))  # CAD +Z(케이블 탭) -> 후방
        gps_occ, gps_px = import_step(app, top_occ, 'B_GPS_M10', 'gps',
                                      matrix((P['gps_x'], P['gps_y'], z_gps0 - CAD_GPS_BOTTOM_Y), *gps_axes))
        gps_b = walk_bodies(gps_px, [])
        for b in gps_b:
            cad_bodies.append((b, 'gps', 'gps'))

        # ---- 더미 (공식 CAD 없음) ----
        motors, props = [], []
        z_m1 = z_seat + P['motor_h']
        z_prop = z_m1 + P['prop_above']
        for tag, ang in ARMS:
            a = math.radians(ang)
            mx = R * math.sqrt(2) * math.cos(a)
            my = R * math.sqrt(2) * math.sin(a)
            motors.append((tag, mx, my))
            disc = cyl((mx, my, z_prop - 1), (mx, my, z_prop + 1), P['prop_d'] / 2)
            subtract(disc, cyl((mx, my, z_prop - 2), (mx, my, z_prop + 2), max(P['adapter_d'] / 2 + 1, 8.0)))
            props.append(part('PropDisc_' + tag, disc, 'prop', 'prop', P['m_prop']))
        gx, gy = P['gps_x'], P['gps_y']
        ped_h = 18.0
        mast = [part('GPS_Pedestal', cyl((gx, gy, z_bp_top), (gx, gy, z_bp_top + ped_h), 11), 'frame', 'gps_ped',
                     P['m_gps_mast'] * 0.4),
                part('GPS_Mast', cyl((gx, gy, z_bp_top + ped_h), (gx, gy, z_gps0), P['gps_mast_d'] / 2), 'carbon',
                     'gps_mast', P['m_gps_mast'] * 0.6)]
        tx = P['tel_x']
        ant = cyl((tx, 60, 0), (tx, 85, 0), 4)
        union(ant, cyl((tx, 85, 0), (tx - 33, 97, -100), 5))
        other = [part('TelemetryAntenna', ant, 'radio', 'tel_ant', P['m_tel'] * 0.4)]
        # 배터리: 봉 사이에 옆으로 세움 (길이 X, 두께 Y, 폭 Z)
        z_bp_bot = CAD_FRAME_BP_BOTTOM_Y + dz
        z_rod = CAD_FRAME_ROD_CENTER_Y + dz
        z_bat_top = z_bp_bot - P['bat_gap']
        z_bat_bot = z_bat_top - P['bat_w']
        bat = [part('Battery', box((P['bat_x'], 0, z_bat_top - P['bat_w'] / 2), (P['bat_l'], P['bat_t'], P['bat_w'])),
                    'battery', 'battery', P['m_bat'])]
        z_cradle_bot = z_bat_bot - 3.5
        if P['cradle_real'] < 0.5:
            # 받침 (임시 형상): 봉 안쪽 벽 2개 + 바닥판, 가운데 고정, 길이 110
            wall_y = P['bat_t'] / 2 + 0.5 + 3.0
            cradle = box((0, wall_y, (z_rod + z_bat_bot) / 2), (110, 6, z_rod - z_bat_bot))
            union(cradle, box((0, -wall_y, (z_rod + z_bat_bot) / 2), (110, 6, z_rod - z_bat_bot)))
            union(cradle, box((0, 0, z_bat_bot - 2.0), (110, 2 * wall_y + 6, 3)))
            bat.append(part('BatteryCradle', cradle, 'carbon', 'cradle', P['m_cradle']))

        dummy_items = []
        # 모터: Holybro AIR2216II 공식 STEP (SunnySky X2212와 크기 비슷), 한 번 불러와 4곳에 배치
        motor_occs = []
        first_motor = None
        for tag, mx, my in motors:
            mm_ = matrix((mx - CAD_MOTOR_AXIS_Y, my, z_seat + CAD_MOTOR_BASE_X), (0, 0, -1), (1, 0, 0), (0, -1, 0))
            if first_motor is None:
                first_motor, mpx = import_step(app, top_occ, 'B_Motor', 'motor', mm_)
                motor_occs.append(mpx)
            else:
                o = top_occ.component.occurrences.addExistingComponent(first_motor.component, mm_)
                motor_occs.append(o.createForAssemblyContext(top_occ))
        motor_bodies = walk_bodies(motor_occs[0], [])
        for o in motor_occs:
            for b in walk_bodies(o, []):
                cad_bodies.append((b, 'motor', 'motor'))

        for cname, parts in (('B_PropDiscs', props), ('B_GPS_Mast', mast),
                             ('B_Antenna', other), ('B_Battery', bat)):
            occ_px, items = add_dummy_component(design, top_occ, cname, parts)
            for b, p in items:
                dummy_items.append((b, p, cname, occ_px))
            adsk.doEvents()

        # ---- 모양 ----
        for b, grp, look in cad_bodies:
            set_look(app, design, b, look)
        for b, p, cname, _ in dummy_items:
            set_look(app, design, b, p['look'])

        # ---- 질량 ----
        group_targets = {
            'pdb': P['m_pdb'], 'top_plate': P['m_top_plate'], 'gear': 2 * P['m_gear_side'],
            'rods': 2 * P['m_rod'], 'misc': P['m_misc'] + 0.6 * P['m_tel'],
        }
        mass_report = {}
        for grp, bodies in groups.items():
            target = P['m_arm'] if grp.startswith('arm_') else group_targets.get(grp, 0.0)
            mass_report['frame/' + grp] = {'target_g': round(target, 1),
                                           'fusion_g': round(apply_group_mass(app, design, 'frame_' + grp, bodies, target), 1)}
        mass_report['fc'] = {'target_g': P['m_fc'], 'fusion_g': round(apply_group_mass(app, design, 'fc', fc_b, P['m_fc']), 1)}
        # PWM: 두 개가 같은 컴포넌트를 공유하므로 한 개 분량 바디로 밀도를 맞춤
        pwm_one = walk_bodies(pwm_occs[0], [])
        apply_group_mass(app, design, 'pwm', pwm_one, P['m_pwm'])
        mass_report['pwm_x2'] = {'target_g': 2 * P['m_pwm'],
                                 'fusion_g': round(sum(b.physicalProperties.mass for b in pwm_b) * 1000, 1)}
        mass_report['gps'] = {'target_g': P['m_gps'], 'fusion_g': round(apply_group_mass(app, design, 'gps', gps_b, P['m_gps']), 1)}
        mot_solid = [b for b in motor_bodies if b.isSolid]
        apply_group_mass(app, design, 'motor2216', mot_solid, P['m_motor'])
        mass_report['motor_x4'] = {'target_g': 4 * P['m_motor'],
                                   'fusion_g': round(sum(b.physicalProperties.mass for o in motor_occs
                                                         for b in walk_bodies(o, []) if b.isSolid) * 1000, 1)}
        by_key = {}
        for b, p, cname, _ in dummy_items:
            by_key.setdefault(p['mkey'], []).append((b, p))
        for key, lst in by_key.items():
            one = [lst[0][0]]
            apply_group_mass(app, design, key, one, lst[0][1]['mass'])
            for b, p in lst:
                if b.material is None or b.material.name != one[0].material.name:
                    b.material = one[0].material
            mass_report[key] = {'target_g': round(sum(p['mass'] for _, p in lst), 1),
                                'fusion_g': round(sum(b.physicalProperties.mass for b, _ in lst) * 1000, 1)}
        # 재질 지정 후 모양 다시 지정
        for b, grp, look in cad_bodies:
            set_look(app, design, b, look)
        for b, p, cname, _ in dummy_items:
            set_look(app, design, b, p['look'])

        fp = top_occ.physicalProperties
        f_cg = fp.centerOfMass
        total = {'mass_g': round(fp.mass * 1000.0, 1),
                 'cg_mm': [round(f_cg.x * 10, 1), round(f_cg.y * 10, 1), round(f_cg.z * 10, 1)]}
        comps = {}
        for i in range(top_occ.childOccurrences.count):
            o = top_occ.childOccurrences.item(i)
            pp = o.physicalProperties
            c = pp.centerOfMass
            comps[o.name] = {'mass_g': round(pp.mass * 1000, 1),
                             'cg_mm': [round(c.x * 10, 1), round(c.y * 10, 1), round(c.z * 10, 1)]}

        bb = top_occ.boundingBox
        bbox = {'min_mm': [round(bb.minPoint.x * 10, 1), round(bb.minPoint.y * 10, 1), round(bb.minPoint.z * 10, 1)],
                'max_mm': [round(bb.maxPoint.x * 10, 1), round(bb.maxPoint.y * 10, 1), round(bb.maxPoint.z * 10, 1)]}
        bbox['size_mm'] = [round(bbox['max_mm'][i] - bbox['min_mm'][i], 1) for i in range(3)]

        # 간섭: 더미 바디 + CAD 부품(점유물 단위)
        ents = [f_px, fc_px, gps_px] + pwm_occs + motor_occs + [b for b, _, _, _ in dummy_items]
        interference = check_interference(design, ents, entity_label)
        try:
            design.snapshots.add()
        except Exception:
            pass

        levels = {'z_ground': z_ground, 'z_bottom_plate_top': z_bp_top, 'z_top_plate_top': z_tp_top,
                  'z_motor_seat': z_seat, 'z_prop_plane': z_prop, 'z_battery_top': z_bat_top,
                  'z_battery_bottom': z_bat_bot, 'z_cradle_bottom': z_cradle_bot, 'z_gps_bottom': z_gps0,
                  'motor_center_xy': R, 'wheelbase': 2 * R * math.sqrt(2)}
        z_mid_cm = (z_ground + z_gps0 + 15) / 2.0 / 10.0
        shots = capture(app, z_mid_cm)

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'fusion_version': app.version,
            'coordinate_note': '+X 기수(Pixhawk 화살표, GPS 쪽), +Y 좌측, +Z 위, 원점 상하판 중간, mm',
            'params': {k: round(v, 3) for k, v in P.items()},
            'levels_mm': {k: round(v, 1) for k, v in levels.items()},
            'total': total,
            'mass_groups': mass_report,
            'components': comps,
            'bounding_box': bbox,
            'interference': interference,
            'screenshots': shots,
            'log': _log,
        }
        with open(os.path.join(OUT_DIR, 'report.json'), 'w', encoding='utf-8') as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        err = os.path.join(OUT_DIR, 'error.txt')
        if os.path.exists(err):
            os.remove(err)

        if SHOW_MESSAGE:
            ui.messageBox(('S500 기본 드론 생성 완료 (공식 CAD)\n\n총 질량: {:.0f} g\nCG: X {:.1f}, Y {:.1f}, Z {:.1f} mm\n'
                           '간섭: {}건\n\n결과 폴더: {}').format(
                total['mass_g'], total['cg_mm'][0], total['cg_mm'][1], total['cg_mm'][2],
                len([x for x in interference if 'error' not in x]), OUT_DIR), 'S500_Base')

    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as f:
                f.write(tb + '\n\nlog:\n' + '\n'.join(_log))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_Base')
        if not SHOW_MESSAGE:
            raise
