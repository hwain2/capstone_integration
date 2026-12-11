# -*- coding: utf-8 -*-
"""
S500 탑재물 배치 + 시야(FOV) (사양서 8장 3~5단계) - 실제 형상 버전

S500_PAYLOAD (부품 하나 = 컴포넌트 하나)
  P_A8mini        SIYI A8 mini        : 공식 매뉴얼 장착 도면 기반 형상 (S500_Models.a8mini)
  P_LidarGimbal   GIMB-2T + TF02-Pro  : Thingiverse 원본 댐퍼 배치 + TF02 공식 도면 (S500_Models)
  P_RearMount     뒤쪽 판 (임시, 5단계에서 실제 설계)
  P_OpticalGimbal GIMB-2T (장치 미정)
  P_DownCamera    Arducam B0200       : 공식 STEP (디바이스마트 첨부)
  P_JetsonPlate   Jetson 판 + 스탠드오프 (단순 형상, jp_real=0일 때만. 실제 판은 S500_JetsonPlate)
  P_Jetson        Jetson Orin Nano Dev Kit : NVIDIA 공식 STEP (받침대 제거)
S500_FOV        시야 원뿔/피라미드, 확보 공간(질량 거의 0)

좌표/단위는 S500_Base와 같음 (+X 기수, +Y 좌측, +Z 위, 원점 상하판 중간, mm).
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
BASE_PATH = os.path.join(SCRIPTS, 'S500_Base', 'S500_Base.py')
MODELS_PATH = os.path.join(SCRIPT_DIR, 'S500_Models.py')
CAD_DIR = os.path.join(SCRIPTS, 'S500_Base', 'cad')
DCAM_STEP = os.path.join(CAD_DIR, 'dcam_b0200', 'B0200.STEP')
JETSON_STEP = os.path.join(CAD_DIR, 'jetson_orin_nano_devkit', 'extracted', 'P3766-P3768SKU4-P3767ENVELOPE.stp')
ROOT_NAME = 'S500_PAYLOAD'
FOV_NAME = 'S500_FOV'
BASE_NAME = 'S500_BASE'
RESET_PARAMS = False
SHOW_MESSAGE = True

CAD_ROD_BOTTOM_Y = -20.01

# Arducam B0200 STEP (Y가 위, 렌즈가 +Y): 보드 뒷면 Y, 렌즈 끝 Y
DCAM_BACK_Y, DCAM_LENS_Y = -5.62, 21.52
DCAM_PCB_BACK_Y = -1.1      # 기판 뒷면 (STEP 측정: 기판 1.1 mm, 뒷면 커넥터 4.5 mm, 구멍 Ø2.5 34 x 34)
# Jetson devkit STEP (Z가 위): 장착 구멍 (0,0),(86,0),(0,58),(86,58), PCB 밑면 Z=0, 아래 부품 -4.8, 팬 위 29.9
JET_HOLES = ((0, 0), (86, 0), (0, 58), (86, 58))
JET_HOLE_C = (43.0, 29.0)
JET_ENV = (-4.0, 96.0, -18.9, 68.2, -4.8, 29.9)   # x0,x1,y0,y1,z0,z1 (받침대 제외)
JET_FAN_C = (49.0, 42.0)
JET_REMOVE = ('375-0137',)                         # 바닥 플라스틱 받침대

PARAMS = [
    # --- 앞쪽 마운트 판 (실제 부품은 S500_FrontMount) ---
    ('fm_x', '114 mm', 'mm', '앞쪽 판 중심 X [설계값]'),
    ('fm_y', '-14.5 mm', 'mm', '앞쪽 판 중심 Y [설계값]'),
    ('fm_len', '84 mm', 'mm', '앞쪽 판 X 길이 [설계값]'),
    ('fm_w', '191 mm', 'mm', '앞쪽 판 Y 폭 [설계값]'),
    ('fm_slot', '38 mm', 'mm', '앞쪽 판 가운데 홈 폭, 배터리 통로 [설계값]'),
    ('fm_slot_len', '24 mm', 'mm', '앞쪽 판 홈 길이 (판 뒤끝부터, X 96까지) [설계값]'),
    ('fm_t', '5 mm', 'mm', '앞쪽 판 두께 (PETG, 댐퍼 턱 3 mm 포함) [설계값]'),
    ('fm_saddle', '8 mm', 'mm', '봉 중심에서 판 윗면까지 [설계값]'),
    ('fm_real', '1', '', '1이면 실제 앞쪽 마운트 사용 (단순 판 안 만듦)'),
    ('m_fm', '30', '', '단순 앞쪽 판 질량 g, fm_real=0일 때만 [임시값]'),
    # --- SIYI A8 mini ---
    ('a8_x', '112 mm', 'mm', 'A8 mini 마운팅 보드 중심 X [설계값]'),
    ('a8_y', '49 mm', 'mm', 'A8 mini 마운팅 보드 중심 Y, 배터리 통로 바깥 [설계값]'),
    ('m_a8', '110', '', 'A8 mini 질량 g, 케이블 여유 포함 [사양서]'),
    ('a8_hfov', '81 deg', 'deg', 'A8 mini 수평 시야각 [공개값]'),
    ('a8_vfov', '52 deg', 'deg', 'A8 mini 수직 시야각, 16:9 환산 [계산값]'),
    # --- 라이다 짐벌 (GIMB-2T) + TF02-Pro ---
    ('lg_x', '114 mm', 'mm', '라이다 짐벌 댐퍼 중심 X [설계값]'),
    ('lg_y', '-64 mm', 'mm', '라이다 짐벌 댐퍼 중심 Y [설계값]'),
    ('m_lg', '165', '', '라이다용 GIMB-2T 질량 g [공개값 SpeedyFPV]'),
    ('m_tf', '50', '', 'TF02-Pro 질량 g, 케이블 포함 [공개값]'),
    ('tf_pitch_max', '0 deg', 'deg', '라이다 짐벌 틸트 위쪽 끝 [임시값]'),
    ('tf_pitch_min', '-90 deg', 'deg', '라이다 짐벌 틸트 아래쪽 끝 [임시값]'),
    ('tf_fov', '3 deg', 'deg', 'TF02-Pro 빔 각도 [공개값]'),
    # --- 뒤쪽 판 + 광통신 짐벌 ---
    ('rm_x', '-134 mm', 'mm', '뒤쪽 판 중심 X [임시값]'),
    ('rm_len', '82 mm', 'mm', '뒤쪽 판 X 길이 [임시값]'),
    ('rm_w', '100 mm', 'mm', '뒤쪽 판 Y 폭 [임시값]'),
    ('rm_t', '5 mm', 'mm', '뒤쪽 판 두께 (실제 뒤쪽 마운트와 공용) [설계값]'),
    ('rm_real', '1', '', '1이면 실제 뒤쪽 마운트(S500_RearMount)를 쓰고 단순 판은 만들지 않음'),
    ('m_rm', '30', '', '단순 뒤쪽 판 질량 g, rm_real=0일 때만 [임시값]'),
    ('og_x', '-140 mm', 'mm', '광통신 짐벌 댐퍼 중심 X (앞 댐퍼가 봉 클램프 뒤, 배터리 멈춤면 뒤) [설계값]'),
    ('og_y', '0 mm', 'mm', '광통신 짐벌 댐퍼 중심 Y [설계값]'),
    ('m_og', '165', '', '광통신 GIMB-2T 질량 g [공개값 SpeedyFPV]'),
    ('m_ogdev', '0', '', '짐벌에 얹는 광통신 장치 질량 g [미정]'),
    ('og_sweep', '30 deg', 'deg', '광통신 지향 범위, 수직 아래 기준 반각 [임시값]'),
    # --- 하방 카메라 Arducam B0200 ---
    ('dc_on_front', '1', '', '1이면 하방 카메라를 앞쪽 판 가운데 아래에 담 (배터리를 아래로 빼기 위해) [설계값]'),
    ('dc_x', '135 mm', 'mm', '하방 카메라 중심 X (앞쪽 판 가운데, A8과 라이다 짐벌 사이) [설계값]'),
    ('dc_y', '-2 mm', 'mm', '하방 카메라 중심 Y [설계값]'),
    ('dc_standoff', '8 mm', 'mm', '앞쪽 판 밑면-카메라 기판 뒷면 M2 스탠드오프 길이 (뒷면 커넥터 4.5 mm) [설계값]'),
    ('dc_hole_sp', '34 mm', 'mm', '카메라 장착 구멍 간격 (정사각, Ø2.5) [공식 STEP 측정]'),
    ('m_dc_stand', '3', '', '카메라 스탠드오프 4개+나사 질량 g, dc_base_real=0일 때만 [추정]'),
    ('dc_base_real', '1', '', '1이면 하방 카메라를 출력 받침(S500_FrontMount의 M_DownCamBase)으로 닮. 금속 스탠드오프 더미는 만들지 않음'),
    ('m_dc', '25', '', '하방 카메라 질량 g, 케이블 제외 [추정]'),
    ('dc_hfov', '92 deg', 'deg', '하방 카메라 수평 시야각, 대각 100°의 16:9 환산 [계산값]'),
    ('dc_vfov', '61 deg', 'deg', '하방 카메라 수직 시야각 [계산값]'),
    ('dc_yaw', '90 deg', 'deg', '하방 카메라 회전, 90=영상 긴 변이 앞뒤 (스키드가 화각 밖) [배치값]'),
    ('bat_x_min', '-35 mm', 'mm', '배터리 X 최소 (뒤쪽 마운트 멈춤면 -112 + 배터리 반길이) [설계값]'),
    ('bat_x_max', '19 mm', 'mm', '배터리 X 최대 (앞쪽 판 홈 끝 96 - 배터리 반길이) [설계값]'),
    # --- Jetson 판 + Jetson Orin Nano Dev Kit ---
    ('jp_real', '1', '', '1이면 실제 Jetson 판(S500_JetsonPlate) 사용, 단순 판/스탠드오프는 만들지 않음'),
    ('jp_z', '40.57 mm', 'mm', 'Jetson 판 아랫면 Z = 상판 윗면 10.57 + 스탠드오프 30 (Pixhawk 윗면 25.0 위 케이블 자리 15.6) [설계값]'),
    ('jp_l', '110 mm', 'mm', '단순 Jetson 판 X 길이, jp_real=0일 때만 [임시값]'),
    ('jp_w', '100 mm', 'mm', '단순 Jetson 판 Y 폭, jp_real=0일 때만 [임시값]'),
    ('jp_t', '4 mm', 'mm', 'Jetson 판 두께 (실제 판과 공용) [설계값]'),
    ('post_d', '6 mm', 'mm', '단순 판 스탠드오프 지름, jp_real=0일 때만 [임시값]'),
    ('post_xf', '12 mm', 'mm', '단순 판 앞쪽 스탠드오프 X, jp_real=0일 때만 [임시값]'),
    ('post_xr', '-57 mm', 'mm', '단순 판 뒤쪽 스탠드오프 X, jp_real=0일 때만 [임시값]'),
    ('m_jp', '40', '', '단순 Jetson 판+스탠드오프 질량 g, jp_real=0일 때만 [임시값]'),
    ('jet_x', '-40 mm', 'mm', 'Jetson 장착 구멍 중심 X [설계값]'),
    ('jet_rot', '-90 deg', 'deg', 'Jetson 방향 (NVIDIA STEP 좌표를 Z축으로 돌린 각): -90 = 포트 뒤쪽, 0 = 포트 오른쪽(긴 변 앞뒤, 케이스용) [설계값]'),
    ('jet_standoff', '8 mm', 'mm', 'Jetson 판 윗면-캐리어 PCB 밑면 = M2.5x8 스탠드오프 (아래 M.2 부품 4.8 mm) [설계값]'),
    ('m_jet', '174', '', 'Jetson Orin Nano Dev Kit 질량 g [공개값 NVIDIA 포럼 0.174 kg, 받침대 대신 SSD/케이블]'),
    ('fan_clear', '12 mm', 'mm', 'Jetson 팬 위 확보 공간 [사양서 10-15]'),
    # --- 표시 길이 ---
    ('fov_len', '400 mm', 'mm', '시야 원뿔/피라미드 표시 길이'),
    ('tf_len', '800 mm', 'mm', 'TF02-Pro 빔 표시 길이'),
]

OBSOLETE_PARAMS = ['tf_x', 'tf_y', 'tf_l', 'tf_w', 'tf_h', 'tf_pitch', 'a8_w', 'a8_h', 'lg_d', 'lg_w', 'lg_h',
                   'og_d', 'og_w', 'og_h', 'jet_l', 'jet_w', 'jet_h', 'jet_iso', 'dc_s', 'dc_h', 'bat_slide']

PAYLOAD_LOOKS = {
    'mount':   (70, 70, 80, None),
    'a8':      (70, 70, 72, None),
    'tf02':    (25, 25, 25, None),
    'og':      (110, 110, 120, None),
    'dcam':    (40, 40, 40, None),
    'jplate':  (50, 50, 55, None),
    'post':    (150, 150, 155, None),
    'fov_a8':  (40, 200, 80, 0.15),
    'fov_tf':  (230, 40, 40, 0.35),
    'fov_dc':  (40, 120, 230, 0.15),
    'fov_og':  (170, 60, 200, 0.15),
    'keepout': (250, 150, 30, 0.25),
}

A8_PITCHES = [25, 10, 0, -45, -90]


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def load_params(design):
    ups = design.userParameters
    for name in OBSOLETE_PARAMS:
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
        v = p.value
        if unit == 'mm':
            v *= 10.0
        elif unit == 'deg':
            v = math.degrees(v)
        vals[name] = v
    return vals


def base_param_mm(design, name, default):
    p = design.userParameters.itemByName(name)
    return p.value * 10.0 if p else default


def norm(v):
    l = math.sqrt(sum(c * c for c in v))
    return tuple(c / l for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def addv(a, b, s=1.0):
    return tuple(a[i] + s * b[i] for i in range(3))


def scl(a, s):
    return tuple(c * s for c in a)


def perp(n):
    t = (0, 0, 1) if abs(n[2]) < 0.9 else (1, 0, 0)
    return norm(cross(n, t))


def heading(pitch_deg, yaw_deg=0.0):
    th, ps = math.radians(pitch_deg), math.radians(yaw_deg)
    f = (math.cos(th) * math.cos(ps), math.cos(th) * math.sin(ps), math.sin(th))
    r = (math.sin(ps), -math.cos(ps), 0.0)
    return f, r


class Geo:
    def __init__(self, B):
        self.B = B

    def halfspace(self, apex, n, S):
        n = norm(n)
        return self.B.box(addv(apex, n, -S / 2), (S, S, S), n, perp(n))

    def pyramid(self, apex, f, r, h_deg, v_deg, L):
        f, r = norm(f), norm(r)
        u = cross(r, f)
        a, b = math.radians(h_deg / 2), math.radians(v_deg / 2)
        S = 4 * L
        body = self.B.box(addv(apex, f, L / 2), (L, S, S), f, r)
        for n in (addv(scl(r, math.cos(a)), f, -math.sin(a)), addv(scl(r, -math.cos(a)), f, -math.sin(a)),
                  addv(scl(u, math.cos(b)), f, -math.sin(b)), addv(scl(u, -math.cos(b)), f, -math.sin(b))):
            self.B.tbm().booleanOperation(body, self.halfspace(apex, n, S), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return body

    def cone(self, apex, f, half_deg, L):
        f = norm(f)
        far = addv(apex, f, L)
        R = L * math.tan(math.radians(half_deg))
        return self.B.tbm().createCylinderOrCone(self.B.pt(*apex), 0.005, self.B.pt(*far), R / 10.0)


def solid_bodies(B, occ):
    out = []
    for b in B.walk_bodies(occ, []):
        try:
            if b.isSolid and b.volume > 0:
                out.append(b)
        except Exception:
            pass
    return out


def import_step(app, parent_occ, name, path, m):
    if not os.path.exists(path):
        raise RuntimeError('CAD 파일 없음: ' + path)
    occ = parent_occ.component.occurrences.addNewComponent(m)
    occ.component.name = name
    opts = app.importManager.createSTEPImportOptions(path)
    opts.isViewFit = False
    app.importManager.importToTarget2(opts, occ.component)
    return occ, occ.createForAssemblyContext(parent_occ)


# ---------------------------------------------------------------------------
def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    os.makedirs(OUT_DIR, exist_ok=True)
    B = None
    try:
        B = load_mod('S500_Base_lib', BASE_PATH)
        M = load_mod('S500_Models_lib', MODELS_PATH)
        B.OUT_DIR = OUT_DIR
        B.LOOKS.update(PAYLOAD_LOOKS)
        G = Geo(B)
        part = B.part

        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        base_occ = None
        for occ in [root.occurrences.item(i) for i in range(root.occurrences.count)]:
            if occ.component.name in (ROOT_NAME, FOV_NAME):
                occ.deleteMe()
            elif occ.component.name == BASE_NAME:
                base_occ = occ
        if base_occ is None:
            raise RuntimeError('S500_BASE가 없습니다. S500_Base 스크립트를 먼저 실행하세요.')

        P = load_params(design)
        dz = -B.CAD_FRAME_PLATE_MID_Y
        z_tp_top = B.CAD_FRAME_TP_TOP_Y + dz
        z_rod_bot = CAD_ROD_BOTTOM_Y + dz
        z_rod_c = B.CAD_FRAME_ROD_CENTER_Y + dz
        z_ground = B.CAD_FRAME_GROUND_Y + dz
        bat_x = base_param_mm(design, 'bat_x', 0.0)
        p = design.userParameters.itemByName('m_bat')
        m_bat = p.value if p else 499.0
        bat_l = base_param_mm(design, 'bat_l', 153.0)
        bat_w = base_param_mm(design, 'bat_w', 44.0)
        bat_t = base_param_mm(design, 'bat_t', 34.0)
        z_bat_top = B.CAD_FRAME_BP_BOTTOM_Y + dz - base_param_mm(design, 'bat_gap', 2.5)
        z_bat_bot = z_bat_top - bat_w
        z_cradle_bot = z_bat_bot - 3.5
        gps_h = base_param_mm(design, 'gps_mast_h', 100.0)

        pay_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        pay_occ.component.name = ROOT_NAME
        fov_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        fov_occ.component.name = FOV_NAME

        comps = {}
        fovs = []          # (part, sensor_component_name)

        # ---- 앞쪽 ----
        z_fm_top = z_rod_c - P['fm_saddle']
        z_fm_bot = z_fm_top - P['fm_t']
        if P['fm_real'] < 0.5:
            comps['P_FrontMount'] = [part('FrontPlate', B.box((P['fm_x'], P['fm_y'], z_fm_top - P['fm_t'] / 2),
                                                             (P['fm_len'], P['fm_w'], P['fm_t'])), 'mount', 'p_fm', P['m_fm'])]
        a8x, a8y = P['a8_x'], P['a8_y']
        comps['P_A8mini'] = M.moved(B, M.a8mini(B, 'A8', P['m_a8']), M.matrix(B, (a8x, a8y, z_fm_bot)))
        cam_c = (a8x, a8y, z_fm_bot + M.A8_CAM_Z)
        for pitch in A8_PITCHES:
            f, r = heading(pitch)
            name = 'FOV_A8_p{:+d}'.format(pitch)
            fovs.append((part(name, G.pyramid(addv(cam_c, f, 27), f, r, P['a8_hfov'], P['a8_vfov'], P['fov_len']),
                              'fov_a8', 'fov_' + name, 0.001), 'P_A8mini'))

        lx, ly = P['lg_x'], P['lg_y']
        tf = M.moved(B, M.tf02pro(B, 'LG', P['m_tf']), M.matrix(B, (0, 0, M.GB_PITCH_Z)))
        lg = M.gimb2t(B, 'LG', P['m_lg'], side=-1) + tf
        comps['P_LidarGimbal'] = M.moved(B, lg, M.matrix(B, (lx, ly, z_fm_bot)))
        tf_c = (lx, ly, z_fm_bot + M.GB_PITCH_Z)
        p0, p1 = P['tf_pitch_max'], P['tf_pitch_min']
        for pitch in sorted({round(p0), round((p0 + p1) / 2), round(p1)}, reverse=True):
            f, r = heading(pitch)
            name = 'FOV_TF02_p{:+d}'.format(int(pitch))
            fovs.append((part(name, G.cone(addv(tf_c, f, M.TF_BODY_D / 2 + 1), f, P['tf_fov'] / 2, P['tf_len']),
                              'fov_tf', 'fov_' + name, 0.001), 'P_LidarGimbal'))

        # ---- 뒤쪽 ----
        z_rm_bot = z_rod_c - P['fm_saddle'] - P['rm_t']
        if P['rm_real'] < 0.5:
            comps['P_RearMount'] = [part('RearPlate', B.box((P['rm_x'], 0, z_rm_bot + P['rm_t'] / 2),
                                                           (P['rm_len'], P['rm_w'], P['rm_t'])), 'mount', 'p_rm', P['m_rm'])]
        ox, oy = P['og_x'], P['og_y']
        comps['P_OpticalGimbal'] = M.moved(B, M.gimb2t(B, 'OG', P['m_og'] + P['m_ogdev'], side=1), M.matrix(B, (ox, oy, z_rm_bot)))
        fovs.append((part('FOV_OpticalGimbal', G.cone((ox, oy, z_rm_bot + M.GB_PITCH_Z - 25), (0, 0, -1), P['og_sweep'], P['fov_len']),
                          'fov_og', 'fov_og', 0.001), 'P_OpticalGimbal'))

        # ---- 하방 카메라 시야 (본체는 STEP로 아래에서 불러옴) ----
        f, r = heading(-90, P['dc_yaw'])
        if P['dc_on_front'] >= 0.5:
            # 앞쪽 판 밑면에 M2 인서트 + 스탠드오프로 매달고 렌즈는 아래
            z_pcb_back = z_fm_bot - P['dc_standoff']
            dc_oz = z_pcb_back + DCAM_PCB_BACK_Y
            hs = P['dc_hole_sp'] / 2
            stands = []
            for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
                hx, hy = P['dc_x'] + sx * hs, P['dc_y'] + sy * hs
                stands.append(part('DC_Standoff_{}'.format(i + 1), B.cyl((hx, hy, z_pcb_back), (hx, hy, z_fm_bot), 2.2),
                                   'post', 'p_dc_stand', P['m_dc_stand'] / 4))
            if P['dc_base_real'] < 0.5:
                comps['P_DownCameraStandoffs'] = stands
        else:
            dc_oz = z_cradle_bot + DCAM_BACK_Y
        z_dc_lens = dc_oz - DCAM_LENS_Y
        fovs.append((part('FOV_DownCamera', G.pyramid((P['dc_x'], P['dc_y'], z_dc_lens - 1), f, r, P['dc_hfov'], P['dc_vfov'], P['fov_len']),
                          'fov_dc', 'fov_dc', 0.001), 'P_DownCamera'))
        # 배터리가 움직일 수 있는 전체 범위 (bat_x_min ~ bat_x_max) - 여기에 다른 부품이 들어오면 안 됨
        fovs.append((part('KeepOut_BatterySlide', B.box(((P['bat_x_min'] + P['bat_x_max']) / 2, 0, (z_bat_top + z_bat_bot) / 2),
                                                        (P['bat_x_max'] - P['bat_x_min'] + bat_l, bat_t, bat_w)),
                          'keepout', 'fov_batslide', 0.001), 'B_Battery'))

        # ---- 위쪽: Jetson 판, 스탠드오프 ----
        jx, jp_z = P['jet_x'], P['jp_z']
        jplate = []
        if P['jp_real'] < 0.5:
            jplate.append(part('JetsonPlate', B.box((jx, 0, jp_z + P['jp_t'] / 2), (P['jp_l'], P['jp_w'], P['jp_t'])), 'jplate', 'p_jp', P['m_jp'] * 0.5))
            py = P['jp_w'] / 2 - 8
            for i, (px_, sy) in enumerate(((P['post_xf'], 1), (P['post_xf'], -1), (P['post_xr'], 1), (P['post_xr'], -1))):
                jplate.append(part('Standoff_{}'.format(i + 1), B.cyl((px_, sy * py, z_tp_top), (px_, sy * py, jp_z), P['post_d'] / 2),
                                   'post', 'p_post', P['m_jp'] * 0.1))
        z_pcb = jp_z + P['jp_t'] + P['jet_standoff']
        rot = math.radians(P['jet_rot'])
        cr, sr = round(math.cos(rot), 9), round(math.sin(rot), 9)
        # Jetson STEP 원점: 장착 구멍 가운데(JET_HOLE_C)가 (jet_x, 0)에 오도록
        o_j = (jx - (cr * JET_HOLE_C[0] - sr * JET_HOLE_C[1]), -(sr * JET_HOLE_C[0] + cr * JET_HOLE_C[1]), z_pcb)

        def jw(xf, yf):                                        # Jetson 파일 좌표 -> 세계 좌표 (jet_rot -90 = 포트 뒤쪽)
            return (o_j[0] + cr * xf - sr * yf, o_j[1] + sr * xf + cr * yf)
        if P['jp_real'] < 0.5:
            for i, (hx, hy) in enumerate(JET_HOLES):
                wx, wy = jw(hx, hy)
                jplate.append(part('JetsonStandoff_{}'.format(i + 1), B.cyl((wx, wy, jp_z + P['jp_t']), (wx, wy, z_pcb), 2.5),
                                   'post', 'p_jstand', P['m_jp'] * 0.025))
            comps['P_JetsonPlate'] = jplate
        ex0, ex1, ey0, ey1, ez0, ez1 = JET_ENV
        wxa, wya = jw(ex0, ey0)
        wxb, wyb = jw(ex1, ey1)
        fovs.append((part('KeepOut_JetsonEnvelope', B.box(((wxa + wxb) / 2, (wya + wyb) / 2, z_pcb + (ez0 + ez1) / 2),
                                                          (abs(wxb - wxa), abs(wyb - wya), ez1 - ez0)),
                          'keepout', 'fov_jenv', 0.001), 'P_Jetson'))
        fx, fy = jw(*JET_FAN_C)
        fovs.append((part('KeepOut_JetsonFan', B.box((fx, fy, z_pcb + ez1 + P['fan_clear'] / 2), (60, 60, P['fan_clear'])),
                          'keepout', 'fov_keepout', 0.001), 'P_Jetson'))

        # ---- Fusion에 추가 (형상 부품) ----
        order = [c for c in ['P_FrontMount', 'P_A8mini', 'P_LidarGimbal', 'P_RearMount', 'P_OpticalGimbal', 'P_JetsonPlate',
                             'P_DownCameraStandoffs'] if c in comps]
        pay_items = []
        for cname in order:
            occ_px, items = B.add_dummy_component(design, pay_occ, cname, comps[cname])
            for b, pp in items:
                pay_items.append((b, pp, cname))
            adsk.doEvents()
        fov_px, fov_items = B.add_dummy_component(design, fov_occ, 'FOV_Bodies', [x[0] for x in fovs])
        sensor_of = {x[0]['name']: x[1] for x in fovs}

        # ---- STEP 부품: 하방 카메라, Jetson ----
        dc_occ, dc_px = import_step(app, pay_occ, 'P_DownCamera', DCAM_STEP,
                                    M.matrix(B, (P['dc_x'], P['dc_y'], dc_oz), (1, 0, 0), (0, 0, -1), (0, 1, 0)))
        dc_bodies = solid_bodies(B, dc_px)
        B.apply_group_mass(app, design, 'p_dc', dc_bodies, P['m_dc'])
        for b in dc_bodies:
            B.set_look(app, design, b, 'dcam')
        adsk.doEvents()
        j_occ, j_px = import_step(app, pay_occ, 'P_Jetson', JETSON_STEP,
                                  M.matrix(B, o_j, (cr, sr, 0), (-sr, cr, 0), (0, 0, 1)))
        top = j_px.childOccurrences.item(0) if j_px.childOccurrences.count else j_px
        for o in [top.childOccurrences.item(i) for i in range(top.childOccurrences.count)]:
            if o.name.startswith(JET_REMOVE):
                try:
                    o.nativeObject.deleteMe() if o.nativeObject else o.deleteMe()
                except Exception:
                    B.log('Jetson 받침대 삭제 실패')
        j_bodies = solid_bodies(B, j_px)
        B.apply_group_mass(app, design, 'p_jet', j_bodies, P['m_jet'])

        # ---- 질량/모양 (형상 부품) ----
        for b, pp, cname in pay_items:
            B.set_look(app, design, b, pp['look'])
        for b, pp in fov_items:
            B.set_look(app, design, b, pp['look'])
        by_key = {}
        for b, pp, cname in pay_items:
            by_key.setdefault(pp['mkey'], []).append((b, pp))
        for b, pp in fov_items:
            by_key.setdefault(pp['mkey'], []).append((b, pp))
        for key, lst in by_key.items():
            first = [lst[0][0]]
            B.apply_group_mass(app, design, key, first, lst[0][1]['mass'])
            for b, pp in lst[1:]:
                if b.material is None or b.material.name != first[0].material.name:
                    b.material = first[0].material
        for b, pp, cname in pay_items:
            B.set_look(app, design, b, pp['look'])
        for b, pp in fov_items:
            B.set_look(app, design, b, pp['look'])

        # ---- 질량 / CG ----
        def props(occ):
            pp = occ.physicalProperties
            c = pp.centerOfMass
            return pp.mass * 1000.0, (c.x * 10, c.y * 10, c.z * 10)

        mb, cb = props(base_occ)
        mp, cp = props(pay_occ)
        mt = mb + mp
        cg = tuple((mb * cb[i] + mp * cp[i]) / mt for i in range(3))
        comp_rows = {}
        for i in range(pay_occ.childOccurrences.count):
            o = pay_occ.childOccurrences.item(i)
            m, c = props(o)
            comp_rows[o.component.name] = {'mass_g': round(m, 1), 'cg_mm': [round(v, 1) for v in c]}
        bat_x_suggest = bat_x - mt * cg[0] / m_bat

        # ---- 간섭: 물리 간섭 + 시야 가림 (Jetson 상세 형상 대신 외곽 상자로 검사) ----
        base_children = [base_occ.childOccurrences.item(i) for i in range(base_occ.childOccurrences.count)]
        ents = base_children + [b for b, _, _ in pay_items] + dc_bodies + [b for b, _ in fov_items]
        raw = B.check_interference(design, ents, B.entity_label)
        fov_names = set(sensor_of.keys())
        physical, fov_hits, errors = [], {}, []
        for r_ in raw:
            if 'error' in r_:
                errors.append(r_['error'])
                continue
            a, b_ = r_['a'], r_['b']
            fa = [n for n in fov_names if n in a]
            fb = [n for n in fov_names if n in b_]
            if fa and fb:
                continue
            if fa or fb:
                fname = (fa or fb)[0]
                other = b_ if fa else a
                if sensor_of[fname] in other:
                    continue
                fov_hits.setdefault(fname, []).append({'part': other, 'volume_mm3': r_['volume_mm3']})
                continue
            if ROOT_NAME in a or ROOT_NAME in b_:
                physical.append(r_)

        z_mid_cm = (z_ground + 120) / 2.0 / 10.0
        shots = B.capture(app, z_mid_cm)

        report = {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'params': {k: round(v, 3) for k, v in P.items()},
            'base': {'mass_g': round(mb, 1), 'cg_mm': [round(v, 1) for v in cb]},
            'payload': {'mass_g': round(mp, 1), 'cg_mm': [round(v, 1) for v in cp]},
            'total': {'mass_g': round(mt, 1), 'cg_mm': [round(v, 1) for v in cg]},
            'battery': {'bat_x_now': round(bat_x, 1), 'm_bat': m_bat, 'bat_x_for_cg_x_zero': round(bat_x_suggest, 1)},
            'payload_components': comp_rows,
            'physical_interference': physical,
            'fov_obstructions': fov_hits,
            'interference_errors': errors,
            'levels_mm': {'front_plate_bottom': round(z_fm_bot, 2), 'rear_plate_bottom': round(z_rm_bot, 2),
                          'jetson_plate_bottom': round(jp_z, 2), 'jetson_pcb_bottom': round(z_pcb, 2),
                          'jetson_top': round(z_pcb + JET_ENV[5], 2),
                          'gps_bottom': round(B.CAD_FRAME_BP_TOP_Y + dz + gps_h, 2),
                          'lidar_gimbal_bottom': round(z_fm_bot - M.GB_TOTAL_H, 2),
                          'optical_gimbal_bottom': round(z_rm_bot - M.GB_TOTAL_H, 2),
                          'a8_bottom': round(z_fm_bot - M.A8_TOTAL_H, 2), 'ground': round(z_ground, 2)},
            'screenshots': shots,
            'log': B._log,
        }
        with open(os.path.join(OUT_DIR, 'report.json'), 'w', encoding='utf-8') as fh:
            json.dump(report, fh, ensure_ascii=False, indent=2)
        err = os.path.join(OUT_DIR, 'error.txt')
        if os.path.exists(err):
            os.remove(err)
        if SHOW_MESSAGE:
            ui.messageBox(('탑재물 배치 완료\n전체 질량: {:.0f} g\nCG: X {:.1f}, Y {:.1f}, Z {:.1f} mm\n'
                           '물리 간섭: {}건, 시야 가림: {}개 시야\n결과: {}').format(
                mt, cg[0], cg[1], cg[2], len(physical), len(fov_hits), OUT_DIR), 'S500_Payload')
    except Exception:
        tb = traceback.format_exc()
        try:
            with open(os.path.join(OUT_DIR, 'error.txt'), 'w', encoding='utf-8') as fh:
                fh.write(tb + '\n\nlog:\n' + '\n'.join(B._log if B else []))
        except Exception:
            pass
        if ui and SHOW_MESSAGE:
            ui.messageBox('실행 실패:\n{}'.format(tb), 'S500_Payload')
        if not SHOW_MESSAGE:
            raise
