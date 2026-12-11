# -*- coding: utf-8 -*-
"""
탑재물 형상 모델 (공식 도면/공개 자료 기반). 각 함수는 B.part 목록을 돌려줌.
모든 좌표는 부품 로컬 좌표(mm)로 만든 뒤 Matrix3D로 옮김.

근거:
  A8 mini  : SIYI A8 mini User Manual v1.10, 2.1 Installation 'Screw Holes' Position and Distance'
             (M2.5x8 볼트 4개, 구멍 Ø2.7, 간격 25 x 30, 마운팅 보드 약 60 x 43), 외형 55x55x70
  TF02-Pro : Benewake TF02-Pro User Manual Figure 1-2 (69 x 41.5 x 25.8, 몸체 55 x 37, 귀 2.5 두께,
             Ø3 구멍 2개 간격 62, 창 20 x 22.7 두 개)
  GIMB-2T  : Thingiverse thing:1955735 (benlye, CC BY) 원본 SCAD: 댐퍼 64 x 64, 댐퍼 구멍 Ø8.7,
             플랜지 Ø16 x 3. 나머지(모터 2208, 높이)는 판매 사진 비율 추정.
"""

import math
import adsk.core
import adsk.fusion

# 로컬 기준 치수 (근거 위 참조)
A8_BOARD_X, A8_BOARD_Y, A8_BOARD_T = 43.0, 60.0, 2.5
A8_HOLE_DX, A8_HOLE_DY, A8_HOLE_D = 30.0, 25.0, 2.7
A8_DAMPER_X, A8_DAMPER_Y = 12.6, 25.0
A8_CAM_Z = -47.0          # 카메라 헤드 중심 (보드 윗면 기준)
A8_TOTAL_H = 66.0

TF_BODY_D, TF_BODY_W, TF_BODY_H = 25.8, 55.0, 37.0
TF_EAR_T, TF_EAR_SPAN, TF_EAR_HOLE_SPACING, TF_EAR_HOLE_D = 2.5, 69.0, 62.0, 3.0
TF_WIN_W, TF_WIN_H = 20.0, 22.7

GB_DAMPER = 64.0          # 댐퍼 간격 (정사각)
GB_DAMPER_HOLE = 8.7
GB_DAMPER_FLANGE_D, GB_DAMPER_FLANGE_T = 16.0, 3.0
GB_PITCH_Z = -68.0        # 피치축(탑재물 중심) 높이, 댐퍼 윗면 기준
GB_TOTAL_H = 90.5


def matrix(B, origin, xa=(1, 0, 0), ya=(0, 1, 0), za=(0, 0, 1)):
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(B.pt(*origin), B.vec(*xa), B.vec(*ya), B.vec(*za))
    return m


def moved(B, parts, m):
    for p in parts:
        B.tbm().transform(p['body'], m)
    return parts


def a8mini(B, prefix, mass):
    """원점 = 마운팅 보드 윗면 중심, +X = 카메라 정면, 아래로 매달림."""
    box, cyl, union, subtract, part = B.box, B.cyl, B.union, B.subtract, B.part
    board = box((0, 0, -A8_BOARD_T / 2), (A8_BOARD_X, A8_BOARD_Y, A8_BOARD_T))
    for sx in (1, -1):
        for sy in (1, -1):
            subtract(board, cyl((sx * A8_HOLE_DX / 2, sy * A8_HOLE_DY / 2, -A8_BOARD_T - 1),
                                (sx * A8_HOLE_DX / 2, sy * A8_HOLE_DY / 2, 1), A8_HOLE_D / 2))
    dampers = None
    for sx in (1, -1):
        for sy in (1, -1):
            d = cyl((sx * A8_DAMPER_X, sy * A8_DAMPER_Y, -A8_BOARD_T), (sx * A8_DAMPER_X, sy * A8_DAMPER_Y, -A8_BOARD_T - 8), 4.5)
            dampers = d if dampers is None else union(dampers, d)
    z1 = -A8_BOARD_T - 8
    frame = box((0, 0, z1 - 1), (40, 55, 2))                                  # 아래 댐퍼판
    union(frame, cyl((0, 0, z1 - 2), (0, 0, z1 - 14), 15))                    # 요 모터
    union(frame, box((0, 25, (z1 - 14 + A8_CAM_Z) / 2), (14, 6, (z1 - 14) - A8_CAM_Z)))  # 요-피치 연결 암
    union(frame, box((0, 14, z1 - 14 - 1.5), (14, 28, 3)))                  # 요 모터-암 연결
    union(frame, cyl((0, 21, A8_CAM_Z), (0, 28, A8_CAM_Z), 13))              # 피치 모터
    head = box((0, 0, A8_CAM_Z), (40, 40, 38))                               # 카메라 헤드
    union(head, cyl((20, 0, A8_CAM_Z), (26, 0, A8_CAM_Z), 9))                # 렌즈
    return [part(prefix + '_MountingBoard', board, 'a8', 'p_a8_board', mass * 0.08),
            part(prefix + '_Dampers', dampers, 'post', 'p_a8_damp', mass * 0.02),
            part(prefix + '_GimbalFrame', frame, 'a8', 'p_a8_frame', mass * 0.40),
            part(prefix + '_CameraHead', head, 'a8', 'p_a8_head', mass * 0.50)]


def tf02pro(B, prefix, mass):
    """원점 = 몸체 중심, +X = 측정 방향(창), +Z = 위."""
    box, cyl, union, subtract, part = B.box, B.cyl, B.union, B.subtract, B.part
    body = box((0, 0, 0), (TF_BODY_D, TF_BODY_W, TF_BODY_H))
    for s in (1, -1):
        subtract(body, box((TF_BODY_D / 2 - 0.4, s * (TF_WIN_W / 2 + 0.5), 0), (1.0, TF_WIN_W - 1, TF_WIN_H)))
        ear = box((-TF_BODY_D / 2 + TF_EAR_T / 2, s * (TF_BODY_W / 2 + (TF_EAR_SPAN - TF_BODY_W) / 4), 0),
                  (TF_EAR_T, (TF_EAR_SPAN - TF_BODY_W) / 2, 10))
        subtract(ear, cyl((-TF_BODY_D / 2 - 1, s * TF_EAR_HOLE_SPACING / 2, 0),
                          (-TF_BODY_D / 2 + TF_EAR_T + 1, s * TF_EAR_HOLE_SPACING / 2, 0), TF_EAR_HOLE_D / 2))
        union(body, ear)
    return [part(prefix + '_TF02Pro', body, 'tf02', 'p_tf', mass)]


def gimb2t(B, prefix, mass, side=1):
    """원점 = 댐퍼 볼 윗면 중심(마운트 판 밑면), +X = 롤축(정면), 아래로 매달림.
    side=+1이면 피치 모터가 +Y 쪽, -1이면 -Y 쪽. 받침대 중심(탑재물 중심) = (0, 0, GB_PITCH_Z)."""
    box, cyl, union, part = B.box, B.cyl, B.union, B.part
    s = side
    h = GB_DAMPER / 2
    dampers = None
    for sx in (1, -1):
        for sy in (1, -1):
            d = cyl((sx * h, sy * h, 0), (sx * h, sy * h, -12), 7)
            dampers = d if dampers is None else union(dampers, d)
    frame = box((0, 0, -13), (50, 50, 2))                                       # 아래 댐퍼판 (X자)
    for ang in (45, 135):
        a = math.radians(ang)
        frame = union(frame, box((0, 0, -13), (2 * h * math.sqrt(2), 12, 2), (math.cos(a), math.sin(a), 0),
                                 (-math.sin(a), math.cos(a), 0)))
    for sx in (1, -1):
        for sy in (1, -1):
            union(frame, cyl((sx * h, sy * h, -12), (sx * h, sy * h, -14), 9))
    union(frame, box((-8.5, 0, -15), (15, 16, 2)))                               # 롤 모터 브래킷
    union(frame, cyl((-16, 0, -30), (-1, 0, -30), 14))                           # 롤 모터 2208 (축 X)
    union(frame, box((1, s * 28, -30), (4, 56, 8)))                              # 수평 암
    union(frame, box((1, s * 54, (GB_PITCH_Z - 30) / 2 - 2), (4, 4, -30 - GB_PITCH_Z + 12)))  # 수직 암
    union(frame, cyl((0, s * 37, GB_PITCH_Z), (0, s * 52, GB_PITCH_Z), 14))     # 피치 모터 2208 (축 Y)
    union(frame, box((0, s * 36, GB_PITCH_Z), (24, 2, 37)))                      # 받침대 옆판
    union(frame, box((0, s * 4.5, GB_PITCH_Z - 20.5), (30, 63, 4)))             # 받침대 바닥판
    board = box((0, 0, -9.5), (40, 40, 5))                                       # BGC 컨트롤러
    return [part(prefix + '_Dampers', dampers, 'post', 'p_gb_damp_' + prefix, mass * 0.03),
            part(prefix + '_GimbalFrame', frame, 'og', 'p_gb_frame_' + prefix, mass * 0.88),
            part(prefix + '_BGC', board, 'pwm', 'p_gb_bgc_' + prefix, mass * 0.09)]
