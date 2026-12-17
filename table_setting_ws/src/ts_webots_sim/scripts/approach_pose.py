#!/usr/bin/env python3
"""표준 접근 자세 (11/21 팀장: 'IK 로 물체 가까이 → 마지막 집기만 모방학습 정책').

팔 쪽 approach 와 시범 자르기 도구 (tools/trim_lerobot_to_approach.py) 가 이 파일 하나의 정의를 같이 쓴다.
정의 (omx_ik 의 LIMO base 좌표, 손끝 = end_effector_link):
  손끝 x, y  = 물체를 쥘 자리 (쥐는 순간의 손끝 x, y) 바로 위
  손끝 z     = 쥐는 손끝 높이 grasp_z + H0
               납작한 물체(접시·숟가락·젓가락)는 grasp_z ≈ 판 높이 + 약 1 cm → '판 위 약 10 cm'
  숙임 pitch = q2+q3+q4 = PITCH0 (아래로 57도. 시범 사람들이 이 높이에서 실제로 든 각도. 90도는 시범에 거의 없음)
  손목 굴림  = q5 = 0 (손가락이 팔 밑동 방향에 맞춤) 또는 물체 yaw 가 있으면 q5 = q1 - yaw
  IK 가지   = omx_ik.ik 의 elbow-up 하나로 고정 → 어느 자리든 관절 모양이 같다
H0·PITCH0 근거: 시범 4묶음 (하민 접시 1·2, 정후 test3, 11/13 우리 ACT) 에서 쥐기 직전 손끝이 쥐는 높이 + h 를
마지막으로 지나는 프레임의 숙임 중앙값 0.89~1.19 rad, 쥐기까지 남은 길이 중앙값 2~4 s (h = 8~10 cm). docs/setup/approach_trim.md.

usage: approach_pose.py X Y GRASP_Z [YAW]   -> 표준 접근 자세 관절값
       approach_pose.py --table [GRASP_Z] [CSV] -> 닿는 범위 표 (2 cm 격자, 반지름별 요약 출력, CSV 선택)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_ik  # noqa: E402

H0 = 0.09            # 쥐는 손끝 높이 위 (m)
PITCH0 = 1.0         # rad, q2+q3+q4 (pi/2 = 똑바로 아래)
Q5_DEFAULT = 0.0     # 손가락을 팔 밑동 방향에 맞춤
# 납작한 물체에서 쥐는 손끝이 판보다 높은 정도 (11/13 숟가락·젓가락 쥐기 손끝 z 중앙값 0.012, 판 ≈ 0)
GRASP_ABOVE_BOARD = {'plate': 0.02, 'spoon': 0.01, 'chopsticks': 0.01, 'fork': 0.01}

# 자르기 도구가 '표준 자세에 가깝다' 고 볼 범위 (이 값으로 나눈 오차의 제곱합 = 비용)
TOL_Z = 0.02         # m
TOL_PITCH = 0.25     # rad
TOL_XY = 0.03        # m (손끝이 쥘 자리 바로 위에서 벗어난 정도)


def pitch_of(q):
    return q[1] + q[2] + q[3]


def grasp_z_of(board_z, obj):
    """판 높이 → 쥐는 손끝 높이 (팔 쪽). 컵처럼 키 큰 물체는 가르친 쥐기 자세의 손끝 높이를 직접 쓴다."""
    return board_z + GRASP_ABOVE_BOARD.get(obj, 0.01)


def approach_q(x, y, grasp_z, yaw=None, h0=H0, pitch=PITCH0):
    """쥘 자리 (x, y, grasp_z) 의 표준 접근 자세 [q1..q5]. 안 닿으면 ValueError (omx_ik 의 관절 한계 검사 포함)."""
    if yaw is None:
        return omx_ik.ik_q5(x, y, grasp_z + h0, Q5_DEFAULT, pitch)
    return omx_ik.ik(x, y, grasp_z + h0, yaw=yaw, pitch=pitch)


def cost(q, grasp_xyz, h0=H0, pitch=PITCH0):
    """관절값 q 의 손끝이 표준 접근 자세에서 얼마나 먼지 (dz, dpitch, dxy, 비용). 비용 1 = 각 허용 범위 끝 하나."""
    x, y, z = omx_ik.fk(list(q[:5]))
    dz = z - (grasp_xyz[2] + h0)
    dp = pitch_of(q) - pitch
    dxy = math.hypot(x - grasp_xyz[0], y - grasp_xyz[1])
    return dz, dp, dxy, math.sqrt((dz / TOL_Z) ** 2 + (dp / TOL_PITCH) ** 2 + (dxy / TOL_XY) ** 2)


def reach_table(grasp_z, step=0.02, csv_path=None):
    """base 좌표 2 cm 격자에서 표준 접근 자세 IK 가 되는지와 이웃 칸과의 관절 차이 (매끄러움)."""
    xs = [round(0.0 + i * step, 3) for i in range(int(0.5 / step) + 1)]
    ys = [round(-0.4 + i * step, 3) for i in range(int(0.8 / step) + 1)]
    sol = {}
    for x in xs:
        for y in ys:
            try:
                sol[(x, y)] = approach_q(x, y, grasp_z)
            except ValueError:
                pass
    rows = []
    for (x, y), q in sorted(sol.items()):
        jump = 0.0
        for nx, ny in ((x + step, y), (x - step, y), (x, y + step), (x, y - step)):
            n = sol.get((round(nx, 3), round(ny, 3)))
            if n is not None:
                jump = max(jump, max(abs(a - b) for a, b in zip(q[:4], n[:4])))
        r = math.hypot(x - omx_ik.J1[0], y - omx_ik.J1_Y)
        rows.append((x, y, r, q, jump))
    if csv_path:
        with open(csv_path, 'w') as f:
            f.write('x,y,r,q1,q2,q3,q4,q5,max_joint_step_to_neighbor\n')
            for x, y, r, q, j in rows:
                f.write('%.3f,%.3f,%.4f,%s,%.4f\n' % (x, y, r, ','.join('%.4f' % v for v in q), j))
    return rows


def _print_table(grasp_z, csv_path=None):
    rows = reach_table(grasp_z, csv_path=csv_path)
    print('grasp_z=%.3f  tip_z=%.3f  pitch=%.2f  해 있는 칸 %d' % (grasp_z, grasp_z + H0, PITCH0, len(rows)))
    # 반지름별 (팔 축에서) 요약: q1 은 ±2.6 rad 안이면 반지름만으로 정해진다
    for r0 in [i * 0.01 for i in range(5, 46)]:
        try:
            q = approach_q(omx_ik.J1[0] + r0, omx_ik.J1_Y, grasp_z)
            print('  r=%.2f  q2..q4=%s' % (r0, ' '.join('%6.3f' % v for v in q[1:4])))
        except ValueError as e:
            print('  r=%.2f  없음 (%s)' % (r0, str(e)[:60]))
    if rows:
        print('  r 범위 %.3f ~ %.3f m, 이웃 칸 관절 차이 최대 %.3f rad' % (
            min(r[2] for r in rows), max(r[2] for r in rows), max(r[4] for r in rows)))


if __name__ == '__main__':
    a = sys.argv[1:]
    if a[:1] == ['--table']:
        _print_table(float(a[1]) if len(a) > 1 else 0.025, a[2] if len(a) > 2 else None)
    else:
        v = list(map(float, a))
        q = approach_q(v[0], v[1], v[2], yaw=v[3] if len(v) > 3 else None)
        print('[' + ', '.join('%.4f' % x for x in q) + ']')
