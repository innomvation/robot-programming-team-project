#!/usr/bin/env python3
"""LIMO 몸통 보호 상자 + 팔 링크·그리퍼·카메라 브래킷 충돌 검사 (팔 데몬 traj 검사가 쓴다). ROS 없이 돈다.

좌표: omx_ik.py / arm_geom.py 와 같다 = LIMO base_link (몸체 기준점). x 앞, y 왼쪽, z 위. 바닥 z = -0.145.
  - AgileX 공식 limo_ros2 limo_description/urdf/limo_four_diff.xacro (커밋 dcc5a86): base_footprint → base_link z 0.15,
    바퀴 x ±wheelbase/2 = ±0.1, y ±track/2 = ±0.065 (바퀴 원통은 바깥쪽으로 length/2 밀림), z -0.10, 반지름·폭 0.045,
    라이다 (0.103, 0, -0.034) 원통 r 0.032 h 0.016, 깊이 카메라 상자 0.02 × 0.06 × 0.015.
    https://github.com/agilexrobotics/limo_ros2/blob/dcc5a8637f83236ed6778af86ad826e46a20cd92/limo_description/urdf/limo_four_diff.xacro
  - 몸통 모양: 같은 저장소 limo_description/meshes/limo_base.stl (mm) 을 xacro 의 visual origin (z -0.15, yaw 1.57) 으로
    옮겨 범위를 잰 값 (우리 protos/meshes/limo_base.dae 와 범위가 같음). 잰 방법은 아래 각 상자 주석.
  - 깊이 카메라 높이: xacro 는 z 0.3 이지만 메시의 앞 머리 윗면이 0.042 라 맞지 않는다 → 우리 시뮬 LimoOmx.proto 값 0.03 을 쓴다 (xacro 오타로 추정, 확인 필요).
  - 우리 좌표의 바닥은 시뮬 body_origin_height 0.145 (공식 0.15 와 5 mm 차이: 공식 바퀴 아랫면이 base_footprint 위 5 mm).
**실측 아님.** 공식 메시는 LIMO (기본형) 이고 우리 로봇은 LIMO PRO 다. 메시의 세운 판(앞쪽 x 0.028~0.036, 높이 0.10)은
시뮬 팔 받침 자리(팔 기준 x ±0.06)와 겹쳐서 실물에는 없다고 보고 뺐다 (MESH_PANEL 주석, 확인 필요).
아이디어 참고: boss123516/limo-omx-webots (몸통을 상자 여러 개로 나눈 보호 영역). 상자 값·코드는 공식 자료에서 새로 계산.

검사: 팔 링크는 관절 사이 선분 위 점 + 반지름(캡슐), 그리퍼는 몸통·손가락 상자 모서리, 브래킷은 arm_geom 의 점.
점 하나가 (상자 + 반지름 + 여유) 안이거나 바닥 + 반지름 + 여유 아래면 '닿음'.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_geom  # noqa: E402
import omx_ik  # noqa: E402

DECK_Z = -0.004     # 몸통 윗면(흰 판) = 메시 z -0.0035 아래가 몸통 전부 (2,141,829 꼭짓점 중 이 위는 앞 머리·뒤 턱·세운 판뿐)

# (이름, x0, x1, y0, y1, z0, z1) — LIMO base_link 기준 m
BOXES = [
    ('몸통', -0.1630, 0.1585, -0.0950, 0.0950, -0.1256, DECK_Z),            # 메시 전체 범위, 윗면 = 흰 판
    ('뒤 턱', -0.1257, -0.0881, -0.0848, 0.0848, DECK_Z, 0.0397),         # 메시 z > 0, x < -0.05
    ('앞 머리(카메라·라이다 덮개)', 0.0393, 0.1277, -0.0565, 0.0565, DECK_Z, 0.0424),  # 메시 z > 0, x > 0.037
    ('왼쪽 바퀴', -0.145, 0.145, 0.065, 0.110, -0.145, -0.055),           # xacro: x ±0.1 ± r, y 0.065 ~ 0.065 + 0.045, z -0.1 ± r
    ('오른쪽 바퀴', -0.145, 0.145, -0.110, -0.065, -0.145, -0.055),
    ('라이다', 0.071, 0.135, -0.032, 0.032, -0.042, -0.026),             # xacro (0.103, 0, -0.034) r 0.032 h 0.016
    ('본체 카메라', 0.074, 0.094, -0.030, 0.030, 0.0225, 0.0375),         # (0.084, 0, 0.03) 상자 0.02 × 0.06 × 0.015
]


# 메시의 세운 판 (x 0.0276~0.0359, y ±0.040, z 0.05~0.1035): 넣지 않는다. 팔 바닥판 자리(장착점 x ±0.06)와 겹치고,
# 실물에서 매일 하는 '접은 채 joint1 돌리기'(시퀀스 rot) 의 손가락이 이 자리를 지나간다 → 우리 로봇에는 이 판이 없다고 본다 (확인 필요).
MESH_PANEL = ('세운 판(메시)', 0.0276, 0.0359, -0.0402, 0.0402, DECK_Z, 0.1035)


def arm_base_boxes():
    """팔 받침 (LIMO 갑판 → 팔 장착 높이). 모양은 모름 → OMX-F 바닥판 발자국 (follower_01_base.stl x ±0.06, y ±0.075) 으로 둠 (확인 필요).
    장착점 위의 OMX-F 바닥판·link1 은 팔 자기 몸이라 넣지 않는다: 실물에서 매일 쓰는 접은 자세(fold_q)의 손가락이 바닥판 앞 0.3 cm 까지
    내려오므로, 넣으면 접은 자세부터 거부된다 (팔끼리 닿음은 실물 접은 자세로 확인된 것으로 본다)."""
    mx, my, mz = omx_ik.J1[0] - (-0.01125), omx_ik.J1_Y, omx_ik.MOUNT_Z
    # 여유는 0.5 cm 만 (8번째 값): 실물 접은 자세에서 손목이 0.1~0.15 rad 덜 간 채(가짜 팔도 같음) 시퀀스를 시작하면
    # 손끝이 받침 윗면 1.2 cm 위·앞 0.6 cm 를 지난다 — 매일 쓰는 동작이라 닿지 않는 것은 실물로 확인된 셈이다.
    return [('팔 받침', mx - 0.06, mx + 0.06, my - 0.075, my + 0.075, DECK_Z, mz, 0.005)]


def all_boxes():
    return BOXES + arm_base_boxes()


# ---------------------------------------------------------------- 팔 쪽 점 (반지름, m)
R_UPPER = 0.022     # joint2~3 (XL430 28.5 × 34 mm 단면의 반대각선 약 0.022)
R_FORE = 0.020      # joint3~4, joint4~5
SEG_STEP = 0.02     # 선분 위 점 간격
GRIP_BODY = ((0.0, 0.034), (-0.017, 0.017), (-0.013, 0.013))   # link5 그리퍼 몸통 (시뮬 link5 충돌 상자)
FINGERS = ((0.030, 0.072), (-0.032, 0.032), (-0.009, 0.009))    # 손가락 (최대 벌림 포함, 패드 끝 x 0.065 + 여유)


def _seg(a, b, r, name, out):
    n = max(1, int(math.ceil(math.dist(a, b) / SEG_STEP)))
    for i in range(n + 1):
        t = i / float(n)
        out.append((name, [x + (y - x) * t for x, y in zip(a, b)], r))


def arm_points(q, f=None):
    """[(이름, [x, y, z], 반지름)] — 링크 캡슐 점, 그리퍼 상자 모서리, 손끝, 브래킷 점."""
    f = f or arm_geom.frames(q)
    out = []
    p2 = f['j2'][1]
    elbow_up = arm_geom.to_base(f['j2'], [0.0, 0.0, omx_ik.A[1]])
    _seg(p2, elbow_up, R_UPPER, '위팔', out)
    _seg(elbow_up, f['j3'][1], R_UPPER, '위팔', out)
    _seg(f['j3'][1], f['j4'][1], R_FORE, '아래팔', out)
    _seg(f['j4'][1], f['j5'][1], R_FORE, '손목', out)
    for name, (xs, ys, zs) in (('그리퍼 몸통', GRIP_BODY), ('손가락', FINGERS)):
        for x in xs:
            for y in ys:
                for z in zs:
                    out.append((name, arm_geom.to_base(f['j5'], [x, y, z]), 0.0))
    out.append(('손끝', list(f['tool']), 0.0))
    for name, p in arm_geom.bracket_points(q, f=f):
        out.append(('카메라 브래킷 ' + name, p, 0.0))
    return out


def collision(q, floor_z, floor_margin, margin, boxes=None):
    """닿으면 이유 글, 아니면 None. 바닥: 점 z - 반지름 < 바닥 + floor_margin. 상자: 상자를 (반지름 + margin) 만큼 키워서 안."""
    boxes = all_boxes() if boxes is None else boxes
    fz = floor_z + floor_margin
    for name, p, r in arm_points(q):
        x, y, z = p
        if z - r < fz:
            return '%s 높이 %.3f (반지름 %.3f) < 바닥 + 여유 %.3f (z, LIMO 기준점 기준 m)' % (name, z, r, fz)
        for b in boxes:
            bn, x0, x1, y0, y1, z0, z1 = b[:7]
            m = r + (b[7] if len(b) > 7 else margin)
            if x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m and z0 - m <= z <= z1 + m:
                return '%s (%.3f, %.3f, %.3f) 가 LIMO 몸통 보호 상자 [%s] (여유 %.3f) 안' % (name, x, y, z, bn, m)
    return None


def clearance(q, floor_z, boxes=None):
    """가장 가까운 거리 (m, 반지름 뺀 값) 와 그 짝 — 보고용."""
    boxes = all_boxes() if boxes is None else boxes
    best = (9.0, '')
    for name, p, r in arm_points(q):
        x, y, z = p
        d = z - r - floor_z
        if d < best[0]:
            best = (d, '%s ↔ 바닥' % name)
        for b in boxes:
            bn, x0, x1, y0, y1, z0, z1 = b[:7]
            dd = math.sqrt(max(x0 - x, 0, x - x1) ** 2 + max(y0 - y, 0, y - y1) ** 2 + max(z0 - z, 0, z - z1) ** 2) - r
            if dd < best[0]:
                best = (dd, '%s ↔ %s' % (name, bn))
    return best


if __name__ == '__main__':
    for b in all_boxes():
        print('%-28s x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f' % b[:7] + ('  여유 %.3f' % b[7] if len(b) > 7 else ''))
