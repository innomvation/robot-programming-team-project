#!/usr/bin/env python3
"""approach_plan.py 단위 시험 (ROS 없음). usage: python3 test_approach_plan.py   (윈도우: PYTHONUTF8=1)
보는 것: 쥘 자리 높이·오프셋, 표준 접근 자세가 approach_pose 정의 그대로인지 (시범 자르기 비용 0), 대기점, 안 닿을 때 need_move,
표준과 다른 값 경고, 가는 길이 낮아지면 거부."""
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import omx_ik  # noqa: E402
import approach_pose as AP  # noqa: E402
import approach_plan as APL  # noqa: E402

BZ = APL.BOARD_Z_FIXED
J1 = (omx_ik.J1[0], omx_ik.J1_Y)


def at(r, ang):
    """팔 축에서 거리 r, 방향 ang 인 바닥 점."""
    return J1[0] + r * math.cos(ang), J1[1] + r * math.sin(ang)


def overview_like():
    """저장소에 overview_ref.json 이 없어서 (LIMO 에만 있음) check_approach.py 처럼 cup_2 의 pre 를 전체 보기 자세로 쓴다."""
    with open(os.path.join(HERE, '..', 'config', 'visual_teach', 'cup_2_taught.json'), encoding='utf-8') as f:
        T = json.load(f)
    return T['pre'][:5], T


class T(unittest.TestCase):
    def test_grasp_z(self):
        self.assertAlmostEqual(APL.grasp_spot('cup', (0.1, 0.2), BZ)[2], BZ + 0.092 - 0.018, places=6)
        self.assertAlmostEqual(APL.grasp_spot('plate', (0.1, 0.2), BZ)[2], BZ + 0.02, places=6)
        self.assertAlmostEqual(APL.grasp_spot('spoon', (0.1, 0.2), BZ)[2], BZ + 0.01, places=6)
        self.assertAlmostEqual(APL.grasp_spot('plate', (0.1, 0.2), BZ, grasp_z=0.05)[2], 0.05, places=6)

    def test_offset_is_arm_relative(self):
        x, y = at(0.25, 1.2)
        gx, gy, _ = APL.grasp_spot('plate', (x, y), BZ, offset_rt=(0.03, 0.0))      # 앞(팔에서 멀어짐) 3 cm
        r0, a0 = APL.joint1_frame(x, y)
        r1, a1 = APL.joint1_frame(gx, gy)
        self.assertAlmostEqual(r1 - r0, 0.03, places=6)
        self.assertAlmostEqual(a1, a0, places=6)
        gx, gy, _ = APL.grasp_spot('plate', (x, y), BZ, offset_rt=(0.0, 0.02))      # 왼 2 cm
        self.assertAlmostEqual(math.dist((gx, gy), (x, y)), 0.02, places=6)
        self.assertAlmostEqual(APL.joint1_frame(gx, gy)[0], math.hypot(0.25, 0.02), places=6)

    def test_standard_pose(self):
        for obj in ('cup', 'plate', 'spoon', 'chopsticks'):
            for r in (0.15, 0.22, 0.28):
                for ang in (0.6, 1.2, 1.8, -1.2):
                    xy = at(r, ang)
                    p = APL.plan(obj, xy, BZ, h0=AP.H0)     # 표준 정의 시험: 종류별 기본 (젓가락·숟가락 0.18) 이 아니라 표준 h0 를 명시
                    self.assertTrue(p['ok'], (obj, r, ang, p.get('why')))
                    q, g = p['start_q'], p['grasp_xyz']
                    tip = omx_ik.fk(q)
                    self.assertAlmostEqual(tip[2], g[2] + AP.H0, delta=0.001)
                    self.assertLess(math.dist(tip[:2], g[:2]), 0.002)
                    self.assertAlmostEqual(AP.pitch_of(q), AP.PITCH0, delta=0.001)
                    self.assertEqual(q[4], 0.0)
                    # 시범 자르기 도구와 같은 정의인가: 자르기 비용이 0 이어야 한다
                    self.assertLess(AP.cost(q, g)[3], 0.1)
                    # 같은 입력의 approach_pose 와 같은 값
                    q2 = AP.approach_q(g[0], g[1], g[2])
                    self.assertLess(max(abs(a - b) for a, b in zip(q, q2)), 1e-3)
                    if p['pre_q']:
                        tp = omx_ik.fk(p['pre_q'])
                        self.assertAlmostEqual(tp[2], tip[2] + p['pre_up'], delta=0.001)
                        self.assertGreater(p['pre_up'], 0.0)
                        self.assertLess(math.dist(tp[:2], tip[:2]), 0.002)
                        self.assertAlmostEqual(AP.pitch_of(p['pre_q']), AP.PITCH0, delta=0.001)
                    self.assertEqual(p['warnings'], [] if p['pre_q'] else p['warnings'][:1])
                    self.assertIsNotNone(p['pre_q'], (obj, r, ang))     # 이 범위 (r 0.15~0.28) 는 대기점이 있어야

    def test_pre_lowered_near_reach_end(self):
        # 컵은 r 0.27~0.31 m 에서 6 cm 위 대기점이 안 닿는다 → 낮춘 대기점 (4 cm 또는 2 cm)
        p = APL.plan('cup', at(0.29, 1.2), BZ)
        self.assertTrue(p['ok'])
        self.assertIsNotNone(p['pre_q'])
        self.assertLess(p['pre_up'], APL.PRE_UP)

    def test_yaw(self):
        xy = at(0.22, 1.0)
        p = APL.plan('spoon', xy, BZ, yaw=0.3)
        self.assertTrue(p['ok'])
        q = p['start_q']
        self.assertAlmostEqual(q[4], math.atan2(math.sin(q[0] - 0.3), math.cos(q[0] - 0.3)), delta=1e-3)

    def test_out_of_reach_need_move(self):
        # 팔 축에서 0.40 m (표준 자세 도달 0.34 m 밖), 옆면을 따라 x 방향으로 옮기면 닿는 자리
        xy = (J1[0] + 0.30, J1[1] + 0.27)
        p = APL.plan('plate', xy, BZ)
        self.assertFalse(p['ok'])
        nm = p['need_move']
        self.assertIsNotNone(nm['along_x_m'], nm)
        s = nm['along_x_m']
        self.assertTrue(APL.plan('plate', (xy[0] - s, xy[1]), BZ)['ok'])
        # 1 cm 덜 가면 안 닿아야 (가장 작은 이동량)
        s2 = s - math.copysign(0.01, s)
        if abs(s2) > 1e-9:
            self.assertFalse(APL.plan('plate', (xy[0] - s2, xy[1]), BZ)['ok'])

    def test_too_far_sideways(self):
        p = APL.plan('cup', (0.0, J1[1] + 0.60), BZ)
        self.assertFalse(p['ok'])
        self.assertIsNone(p['need_move']['along_x_m'])
        self.assertIn('why', p['need_move'])

    def test_nonstandard_warns(self):
        xy = at(0.22, 1.0)
        p = APL.plan('plate', xy, BZ, pitch=0.8)
        self.assertTrue(p['ok'])
        self.assertTrue(any('표준과 다른' in w for w in p['warnings']))
        self.assertAlmostEqual(AP.pitch_of(p['start_q']), 0.8, delta=0.001)

    def test_path_from_overview(self):
        ovq, Tc = overview_like()
        gx, gy, _ = omx_ik.fk(Tc['grasp'])
        p = APL.plan('cup', (gx + 0.02, gy - 0.01), BZ, q_from=ovq)
        self.assertTrue(p['ok'], p.get('why'))
        self.assertIsNotNone(p['pre_q'])
        self.assertGreaterEqual(p['path_min_z'], p['tip_start_xyz'][2] - APL.DIP_TOL)

    def test_path_dip_refused(self):
        xy = at(0.22, 1.0)
        p = APL.plan('plate', xy, BZ)
        # 판 가까이 낮게 뻗은 자세에서 출발 → 길이 접근 자세보다 낮다 → 거부
        low = AP.approach_q(*at(0.30, 0.2), BZ + 0.01, h0=0.0)
        p2 = APL.plan('plate', xy, BZ, q_from=low)
        self.assertFalse(p2['ok'])
        self.assertIn('낮아짐', p2['why'])
        self.assertTrue(p['ok'])

    def test_path_min_z(self):
        q = AP.approach_q(*at(0.22, 1.0), BZ + 0.02)
        self.assertAlmostEqual(APL.path_min_z([q, q]), omx_ik.fk(q)[2], places=9)

    def test_h0_by_kind(self):
        """11/23: 젓가락·숟가락은 쥘 자리 위 18 cm, 컵은 표준 9 cm. 11/27: 접시는 7 cm. 요청의 h0 가 있으면 그 값."""
        xy = at(0.22, 1.0)
        for obj, want in (('chopsticks', 0.18), ('spoon', 0.18), ('plate', 0.07), ('cup', AP.H0)):
            p = APL.plan(obj, xy, BZ)
            self.assertTrue(p['ok'], (obj, p.get('why')))
            self.assertAlmostEqual(p['h0'], want, places=9)
            self.assertAlmostEqual(p['tip_start_xyz'][2], p['grasp_xyz'][2] + want, delta=0.001, msg=obj)
        # 표준과 다르면 경고가 남고, 표준(컵)에서는 안 남는다
        self.assertTrue(APL.plan('chopsticks', xy, BZ)['warnings'])
        self.assertTrue(APL.plan('plate', xy, BZ)['warnings'])
        self.assertFalse(APL.plan('cup', xy, BZ)['warnings'])
        # 접시를 표준 9 cm 로 명시하면 예전과 같은 자세 (경고 없음)
        p = APL.plan('plate', xy, BZ, h0=AP.H0)
        self.assertAlmostEqual(p['h0'], AP.H0, places=9)
        self.assertFalse(p['warnings'])
        # 요청 h0 가 종류별 기본보다 먼저
        p = APL.plan('chopsticks', xy, BZ, h0=0.12)
        self.assertAlmostEqual(p['h0'], 0.12, places=9)
        p = APL.plan('plate', xy, BZ, h0=0.18)
        self.assertAlmostEqual(p['h0'], 0.18, places=9)

    def test_h0_reach_shrinks(self):
        """높이를 올리면 닿는 범위가 줄어든다: 같은 자리가 표준 9 cm 는 되고 18 cm 는 안 닿는 구간이 있다. need_move 도 종류별 높이로 계산."""
        found = False
        for r100 in range(28, 36):
            xy = at(r100 / 100.0, 1.2)
            std = APL.plan('chopsticks', xy, BZ, h0=AP.H0)
            hi = APL.plan('chopsticks', xy, BZ)
            if std['ok'] and not hi['ok']:
                found = True
                self.assertIn('need_move', hi)
                self.assertEqual(hi['need_move']['along_x_m'] is None or isinstance(hi['need_move']['along_x_m'], float), True)
        self.assertTrue(found)
        # 가까운 쪽은 18 cm 도 닿는다
        self.assertTrue(APL.plan('chopsticks', at(0.20, 1.2), BZ)['ok'])

    def test_pick_target(self):
        """11/23: scan 직후 대상 고르기 (노드 안). 종류·왼쪽/오른쪽·최근·신뢰도 우선."""
        now = 1000.0
        T = lambda i, obj, x, conf, age=5.0, st='seen', wh='holder': {'id': i, 'obj': obj, 'conf': conf, 'state': st, 'where': wh, 't': now - age,
                                                                      'box': [x - 50, 100, x + 50, 300]}
        tr = {t['id']: t for t in [T('paper_cup#1', 'cup', 546, 0.77), T('paper_cup#2', 'cup', 405, 0.78), T('chopsticks#3', 'chopsticks', 290, 0.61, age=112),
                                   T('chopsticks#5', 'chopsticks', 521, 0.68), T('chopsticks#6', 'chopsticks', 476, 0.25), T('plate#1', 'plate', 280, 0.85),
                                   T('spoon#9', 'spoon', 100, 0.9, st='held')]}
        pk = lambda *a, **k: APL.pick_target(tr, *a, now=now, **k)
        self.assertEqual(pk('cup', 'leftmost')[0]['id'], 'paper_cup#2')
        self.assertEqual(pk('cup', 'rightmost')[0]['id'], 'paper_cup#1')
        self.assertIsNone(pk('cup', 'only')[0])                                   # 둘이라 못 고름
        self.assertEqual(pk('plate', 'only')[0]['id'], 'plate#1')
        # 옛 배치의 기록 (age 112) 은 뺀다, 신뢰도 0.25 는 0.4 이상이 있으면 뺀다 → 남은 것은 #5
        self.assertEqual(pk('chopsticks', 'leftmost')[0]['id'], 'chopsticks#5')
        # 0.4 이상이 하나도 없으면 있는 것 중에서
        tr2 = {k: v for k, v in tr.items() if k != 'chopsticks#5'}
        self.assertEqual(APL.pick_target(tr2, 'chopsticks', 'leftmost', now=now)[0]['id'], 'chopsticks#6')
        self.assertIsNone(pk('spoon', 'leftmost')[0])                              # held 는 제외
        self.assertEqual(pk(None, 'leftmost', want_id='plate#1')[0]['id'], 'plate#1')
        self.assertIsNone(pk(None, 'leftmost', want_id='chopsticks#3')[0])         # 지정해도 옛 기록이면 없음
        self.assertIsNone(APL.pick_target({}, 'cup', 'leftmost', now=now)[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
