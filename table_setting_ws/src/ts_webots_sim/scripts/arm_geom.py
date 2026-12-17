#!/usr/bin/env python3
"""OMX-F 팔의 링크 프레임 정기구학(FK)과 손목 카메라 브래킷 점. ROS 없이 돈다.

좌표: omx_ik.py 와 같다 (LIMO 몸체 기준점, x 앞, y 왼쪽, z 위. 바닥 = -environment.yaml robot.body_origin_height).
링크 길이·관절 위치는 omx_ik.py (OMX-F URDF + 장착 값 D1~D3) 를 그대로 쓴다. omx_ik.fk 는 손끝 한 점만 주고
그리퍼가 수직이 아닐 때 손끝 y 오프셋을 근사한다. 여기서는 회전 행렬로 link5 프레임 전체를 계산한다.

손목 카메라 브래킷 (link5 = joint5 축 위 원점, x = 손가락 방향, z = 그리퍼 '위'):
  모양은 ROBOTIS follower_06_pan_Revised.stl (protos/meshes/omx_f) 에서 읽은 값 (mm, link5 프레임):
    곧은 지지대  x 14.5~20.7, y -10~10, z 14~26 (그 사이에 꼭짓점이 없는 곧은 판)
    카메라 머리  x 10.6~54.1, y -16~16, z 25~66.5 (렌즈 앞 가운데 (49.1, -0.3, 36.1), 36.9도 아래를 봄)
  연장 (environment.yaml robot.camera_bracket_extension, 기본 0.05 m): 곧은 지지대만 link5 +z 로 늘리고 카메라 머리는
  방향을 그대로 둔 채 같은 거리만큼 위로 옮긴다. 실물 연장 길이는 확인 필요 (리드: 5 cm 로 연장했을 것, 다음 LIMO 세션에서 실측).
  아이디어 참고: boss123516/limo-omx-webots (config/mounting.yaml 의 '브래킷 자기 +Z 로 늘리기'). 코드·값은 우리 메시에서 새로 계산.

usage: arm_geom.py --selftest
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import env_config  # noqa: E402
import omx_ik  # noqa: E402

BRACKET_EXT = float(env_config.load()['robot'].get('camera_bracket_extension') or 0.0)

# 브래킷 (link5 프레임, m, 연장 0 기준). 위 머리말의 메시 값
POST_X, POST_Y, POST_Z = (0.0145, 0.0207), (-0.010, 0.010), (0.014, 0.026)
HEAD_X, HEAD_Y, HEAD_Z = (0.0106, 0.0541), (-0.016, 0.016), (0.025, 0.0665)
LENS = (0.0491, -0.0003, 0.0361)
LENS_PITCH = 0.6435            # 렌즈 축이 link5 x 에서 아래로 기운 각 (rad, 36.9도)


def _mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def _rz(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _ry(t):     # +각 = 링크 x 가 아래로 (omx_ik 와 같음)
    c, s = math.cos(t), math.sin(t)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _rx(t):
    c, s = math.cos(t), math.sin(t)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _add(p, v):
    return [p[0] + v[0], p[1] + v[1], p[2] + v[2]]


def frames(q):
    """관절 위치와 회전: {'j1','j2','j3','j4','j5': (R, p)} (j5 = link5 프레임), 'tool': 손끝 점."""
    q1, q2, q3, q4, q5 = q
    p1 = [omx_ik.J1[0], omx_ik.J1_Y, omx_ik.MOUNT_Z + omx_ik.J1[1]]
    R1 = _rz(q1)
    p2 = _add(p1, _mv(R1, [0.0, 0.0, omx_ik.J2_Z]))
    R2 = _mm(R1, _ry(q2))
    p3 = _add(p2, _mv(R2, [omx_ik.A[0], 0.0, omx_ik.A[1]]))
    R3 = _mm(R2, _ry(q3))
    p4 = _add(p3, _mv(R3, [omx_ik.L2, 0.0, 0.0]))
    R4 = _mm(R3, _ry(q4))
    p5 = _add(p4, _mv(R4, [0.0287, 0.0, 0.0]))
    R5 = _mm(R4, _rx(q5))
    tool = _add(p5, _mv(R5, [omx_ik.TOOL - 0.0287, omx_ik.TOOL_Y, 0.0]))
    return {'j1': (R1, p1), 'j2': (R2, p2), 'j3': (R3, p3), 'j4': (R4, p4), 'j5': (R5, p5), 'tool': tool}


def to_base(f, local):
    R, p = f
    return _add(p, _mv(R, local))


def bracket_local(ext=None):
    """브래킷 점 (link5 프레임): 지지대 네 모서리 위아래 + 카메라 머리 상자 8 모서리 + 렌즈. [(이름, (x, y, z))]."""
    e = BRACKET_EXT if ext is None else float(ext)
    out = []
    for x in POST_X:
        for y in POST_Y:
            out.append(('지지대 아래', (x, y, POST_Z[0])))
            out.append(('지지대 위', (x, y, POST_Z[1] + e)))
    for x in HEAD_X:
        for y in HEAD_Y:
            for z in HEAD_Z:
                out.append(('카메라 머리', (x, y, z + e)))
    out.append(('렌즈', (LENS[0], LENS[1], LENS[2] + e)))
    return out


def bracket_points(q, ext=None, f=None):
    """브래킷 점 (LIMO 기준 좌표). [(이름, [x, y, z])]."""
    f = f or frames(q)
    return [(n, to_base(f['j5'], p)) for n, p in bracket_local(ext)]


def bracket_tip(q, ext=None):
    """브래킷 끝점 = 카메라 머리 윗면 가운데 (LIMO 기준)."""
    e = BRACKET_EXT if ext is None else float(ext)
    return to_base(frames(q)['j5'], (sum(HEAD_X) / 2, 0.0, HEAD_Z[1] + e))


def lens_pose(q, ext=None):
    """손목 카메라 렌즈 위치와 보는 방향 (LIMO 기준)."""
    e = BRACKET_EXT if ext is None else float(ext)
    R, _ = frames(q)['j5']
    d = _mv(R, [math.cos(LENS_PITCH), 0.0, -math.sin(LENS_PITCH)])
    return to_base(frames(q)['j5'], (LENS[0], LENS[1], LENS[2] + e)), d


def _selftest():
    ok = True
    # 1) 손끝: 그리퍼가 수직이면 omx_ik.fk 와 정확히 같아야 한다 (fk 의 y 오프셋 식이 그때 정확)
    for q in ([0.0, 0.665, -0.123, 1.028, 0.0], [0.7, 0.2, 0.4, math.pi / 2 - 0.6, 0.3], [-1.2, 0.45, 0.33, 0.79, -1.37]):
        a, b = frames(q)['tool'], omx_ik.fk(q)
        e = max(abs(x - y) for x, y in zip(a, b))
        vert = abs(q[1] + q[2] + q[3] - math.pi / 2) < 1e-9
        good = e < 1e-9 if vert else e < 0.002
        print('tool %s  frames %s  omx_ik.fk %s  차이 %.2e m %s' % (q, [round(v, 4) for v in a], [round(v, 4) for v in b], e,
                                                                  '(수직)' if vert else '(fk 는 1.6 mm 근사)'))
        ok &= good
    # 2) 연장 0 → 0.05: 모든 브래킷 점이 link5 z 방향으로 정확히 5 cm 옮겨짐 (지지대 아래는 그대로)
    q = [0.3, 0.2, 0.1, 0.5, 0.4]
    z5 = _mv(frames(q)['j5'][0], [0, 0, 1])
    for (n, a), (_, b) in zip(bracket_points(q, 0.0), bracket_points(q, 0.05)):
        d = [y - x for x, y in zip(a, b)]
        want = [0.05 * v for v in z5] if n != '지지대 아래' else [0.0, 0.0, 0.0]
        ok &= max(abs(x - y) for x, y in zip(d, want)) < 1e-12
    print('브래킷 연장 0.05: 점 %d 개 이동 검사 %s, 지금 설정값 %.3f m' % (len(bracket_local()), 'OK' if ok else 'FAIL', BRACKET_EXT))
    return ok


if __name__ == '__main__':
    if sys.argv[1:] == ['--selftest']:
        sys.exit(0 if _selftest() else 1)
    print(__doc__)
