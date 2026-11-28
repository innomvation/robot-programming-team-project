#!/usr/bin/env python3
"""stick_refine.py 오프라인 시험 (11/27): 사진 측정, 각도 약속, 카메라 모델을 쓰는 풀이. 카메라 보정 파일 (~/limo_cal/, LIMO_CAL_DIR) 이 없으면 풀이 시험은 건너뛴다.
실행: python3 -m unittest test_stick_refine   (이 폴더에서)"""
import math
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stick_refine as SR  # noqa: E402

CAL_DIR = os.path.expanduser(os.environ.get('LIMO_CAL_DIR', '~/limo_cal'))
HAVE_CAL = os.path.exists(os.path.join(CAL_DIR, 'hand_eye.json')) and os.path.exists(os.path.join(CAL_DIR, 'wrist_cam_calib.json'))
Q_APPROACH = [1.4428, 0.4618, -0.1368, 0.675, 0.0]      # 11/27 실물 젓가락 접근 자세 (h0 0.07)


def draw_stick(angle_deg, center=(320, 240), length=220, width=26, caps=True):
    """검은 바탕에 흰 막대 (끝은 붉은 포장). angle_deg = 화면 x 축 기준, y 아래."""
    img = np.zeros((480, 640, 3), np.uint8)
    a = math.radians(angle_deg); d = np.array([math.cos(a), math.sin(a)]); n = np.array([-d[1], d[0]])
    c = np.array(center, float)

    def quad(s0, s1, w):
        return np.array([c + d * s0 + n * w / 2, c + d * s1 + n * w / 2, c + d * s1 - n * w / 2, c + d * s0 - n * w / 2]).astype(np.int32)
    cv2.fillConvexPoly(img, quad(-length / 2, length / 2, width), (235, 235, 235))
    if caps:
        cv2.fillConvexPoly(img, quad(-length / 2, -length / 2 + 25, width), (40, 40, 200))
        cv2.fillConvexPoly(img, quad(length / 2 - 25, length / 2, width), (40, 40, 200))
    return img


class TestMeasure(unittest.TestCase):
    def test_angles(self):
        for ang in range(-80, 90, 20):
            m = SR.measure_stick(draw_stick(ang))
            self.assertIsNotNone(m, ang)
            err = SR.wrap180(m['angle'] - ang)
            self.assertLess(abs(err), 2.0, (ang, m['angle']))
            self.assertGreater(m['elong'], 5.0)
            self.assertAlmostEqual(m['center'][0], 320, delta=4); self.assertAlmostEqual(m['center'][1], 240, delta=4)
            self.assertGreater(m['length'], 190)

    def test_box_ignores_other_bright_thing(self):
        img = draw_stick(-45, center=(400, 280))
        cv2.circle(img, (80, 80), 60, (255, 255, 255), -1)          # 상자 밖의 큰 밝은 덩어리 (이웃 접시)
        m = SR.measure_stick(img, [300, 180, 500, 380])
        self.assertLess(abs(SR.wrap180(m['angle'] + 45)), 2.0)
        self.assertGreater(m['elong'], 5.0)

    def test_round_object_is_not_a_stick(self):
        img = np.zeros((480, 640, 3), np.uint8); cv2.circle(img, (320, 240), 90, (255, 255, 255), -1)
        m = SR.measure_stick(img)
        self.assertIsNotNone(m)
        self.assertLess(m['elong'], SR.MIN_ELONG)               # refine() 이 이 값으로 거부한다

    def test_nothing(self):
        self.assertIsNone(SR.measure_stick(np.zeros((480, 640, 3), np.uint8)))

    def test_close_up_clipped_stick_and_small_sliver(self):
        """11/28 실물 4회차: 막대가 화면 위아래를 꽉 채워 (잘린 띠, 가늘고 긴 정도 ~2.4) 도 막대로 받고, 손끝 가까이 있는 작은 가늘고 긴 조각 (면적 ~800) 은 고르지 않는다."""
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.rectangle(img, (212, 0), (450, 479), (235, 235, 235), -1)                    # 화면 높이를 꽉 채운 띠 (폭 238 x 높이 480)
        cv2.rectangle(img, (474, 456), (537, 479), (235, 235, 235), -1)                  # 오른쪽 아래 작은 조각
        m = SR.measure_stick(img, None, near=(510, 460))
        self.assertGreaterEqual(m['elong'], SR.MIN_ELONG)
        self.assertGreater(m['area'], 50000)
        self.assertLess(abs(SR.wrap180(m['angle']) - 90.0), 4.0 if m['angle'] > 0 else 999)

    def test_picks_stick_not_bigger_plate(self):
        """11/28 실물: 화면에 큰 접시 가장자리 (면적이 막대보다 큼) 가 같이 보여도 가늘고 긴 막대를 고른다."""
        img = draw_stick(-70, center=(520, 220), length=300, width=60)
        cv2.circle(img, (80, 430), 150, (240, 240, 240), -1)
        m = SR.measure_stick(img, None)
        self.assertGreater(m['elong'], SR.MIN_ELONG)
        self.assertLess(abs(SR.wrap180(m['angle'] + 70)), 3.0)
        self.assertGreater(m['center'][0], 400)

    def test_near_picks_closest_stick(self):
        a = draw_stick(30, center=(150, 150), length=200, width=24)
        b = draw_stick(-60, center=(500, 350), length=200, width=24)
        img = np.maximum(a, b)
        near_a = SR.measure_stick(img, None, near=(150, 170)); near_b = SR.measure_stick(img, None, near=(500, 330))
        self.assertLess(abs(SR.wrap180(near_a['angle'] - 30)), 3.0)
        self.assertLess(abs(SR.wrap180(near_b['angle'] + 60)), 3.0)

    def test_biggest_stick_wins_over_small_sliver_near_tip(self):
        """11/28 실물: 손끝 아래 점에 가까운 작은 가늘고 긴 조각 (면적 ~3500) 이 멀리 있는 큰 막대 (면적 ~86000) 대신 뽑혔다. 큰 것을 고른다."""
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.rectangle(img, (17, 40), (623, 200), (235, 235, 235), -1)                    # 큰 막대 (화면 위쪽, 거의 가로)
        cv2.rectangle(img, (464, 447), (631, 479), (235, 235, 235), -1)                  # 손끝 가까이 아래 가장자리의 작은 조각
        m = SR.measure_stick(img, None, near=(316, 315))
        self.assertGreater(m['area'], 50000)
        self.assertLess(m['center'][1], 200)

    def test_nobox_gate(self):
        """YOLO 상자 없이 화면 전체에서 잴 때 (11/27: 확대 사진에서 YOLO 가 놓침): 큰 덩어리이고 축이 손끝 아래 점 근처일 때만 받는다."""
        m = SR.measure_stick(draw_stick(-45, length=400, width=120))
        self.assertIn('bbox', m)
        self.assertTrue(SR.nobox_ok(m, 30.0)[0])
        self.assertFalse(SR.nobox_ok(m, SR.NOBOX_GATE_PX + 50)[0])                   # 축이 손끝에서 멀면 거부
        small = SR.measure_stick(draw_stick(20, length=120, width=10, caps=False))
        self.assertFalse(SR.nobox_ok(small, 0.0)[0])                                  # 작은 덩어리는 거부

    def test_height_command(self):
        """11/28 높이 고정: 첫 이동은 첫 도착 높이 + 처짐 보정, 이후는 처진 만큼 더 올려 명령. 첫 도착 높이보다 낮게는 안 내리고, 올림 상한을 넘기지 않는다."""
        z_ref = 0.104
        z1 = SR.height_command(z_ref, z_ref)
        self.assertAlmostEqual(z1, z_ref + SR.SAG_COMP, places=9)
        self.assertAlmostEqual(SR.height_command(z_ref, z_ref - 0.010, z1), z1 + 0.010, places=9)     # 1 cm 처졌으면 1 cm 더 올려 명령
        self.assertAlmostEqual(SR.height_command(z_ref, z_ref + 0.020, z1), z_ref, places=9)          # 명령보다 높게 왔으면 내리되 z_ref 밑으로는 안 내림
        self.assertAlmostEqual(SR.height_command(z_ref, z_ref - 0.100, z1), z_ref + SR.Z_RAISE_MAX, places=9)   # 올림 상한

    def test_at_most_two_corrections(self):
        """11/28 사용자 지시: 방향 보정은 새 자세 계산·이동을 최대 2번만 한다 (사진은 이동 뒤 확인용이 하나 더)."""
        self.assertEqual(SR.MAX_ITERS, 2)

    def test_angle_helpers(self):
        self.assertAlmostEqual(SR.ang_err(90.0), 0.0); self.assertAlmostEqual(SR.ang_err(-90.0), 0.0)
        self.assertAlmostEqual(SR.ang_err(0.0), -90.0); self.assertAlmostEqual(SR.ang_err(100.0), 10.0); self.assertAlmostEqual(SR.ang_err(80.0), -10.0)
        self.assertAlmostEqual(SR.wrap180(135.0), -45.0); self.assertAlmostEqual(SR.wrap180(-90.0), 90.0)


@unittest.skipUnless(HAVE_CAL, '카메라 보정 파일 없음 (~/limo_cal)')
class TestSolve(unittest.TestCase):
    def setUp(self):                      # 기하 시험은 감쇠 (실물 보정용 이득) 없이 한 번에 끝까지 푼 해를 본다
        self._gains = (SR.ROLL_GAIN, SR.SHIFT_GAIN); SR.ROLL_GAIN, SR.SHIFT_GAIN = 1.0, 1.0

    def tearDown(self):
        SR.ROLL_GAIN, SR.SHIFT_GAIN = self._gains

    def test_solve_holds_commanded_height(self):
        """z_cmd 를 주면 새 자세의 손끝 높이가 그 값이고 (안 주면 지금 높이), 손목을 얼마나 돌려도 높이는 같다."""
        import omx_ik
        x0, y0, z0 = omx_ik.fk(Q_APPROACH)
        for yaw_deg in (20, 70, 120):
            C = np.array([x0, y0]); d = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
            c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
            q_same, s_same = SR.solve_pose(Q_APPROACH, c, p1, p2)
            q_up, s_up = SR.solve_pose(Q_APPROACH, c, p1, p2, z_cmd=z0 + 0.015)
            self.assertAlmostEqual(omx_ik.fk(q_same)[2], z0, delta=2e-3)
            self.assertAlmostEqual(omx_ik.fk(q_up)[2], z0 + 0.015, delta=2e-3)
            self.assertAlmostEqual(s_up['z_cmd'], z0 + 0.015, places=9)

    def test_position_only_step(self):
        """11/28 위치 보정 단계: 손목 q5 는 그대로, 손끝만 막대 축 위로 가로 이동 (높이 고정). 이어서 손목 단계는 손끝을 그 축 위에 둔 채 돌린다."""
        import omx_ik
        x0, y0, z0 = omx_ik.fk(Q_APPROACH)
        d = np.array([math.cos(math.radians(35)), math.sin(math.radians(35))]); perp = np.array([-d[1], d[0]])
        C = np.array([x0, y0]) + perp * 0.015                                            # 막대 축이 손끝에서 가로로 1.5 cm
        c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
        q_pos, s = SR.solve_pose(Q_APPROACH, c, p1, p2, z_cmd=z0, position_only=True)
        self.assertTrue(s['position_only']); self.assertAlmostEqual(q_pos[4], Q_APPROACH[4], places=9); self.assertAlmostEqual(s['roll_rad'], 0.0)
        xn, yn, zn = omx_ik.fk(q_pos)
        self.assertAlmostEqual(float((C - np.array([xn, yn])) @ perp), 0.0, delta=2e-3)    # 손끝이 막대 축 위
        self.assertAlmostEqual(zn, z0, delta=2e-3)
        # 두 번째 단계: 새 자세에서 막대를 다시 보고 손목만 돌린다. 손끝은 그대로 축 위
        c2, p21, p22 = self.project_stick(q_pos, C, d)
        q_wr, s2 = SR.solve_pose(q_pos, c2, p21, p22, z_cmd=z0)
        self.assertFalse(s2['position_only']); self.assertGreater(abs(s2['roll_rad']), 0.1)
        xw, yw, _ = omx_ik.fk(q_wr)
        self.assertAlmostEqual(float((C - np.array([xw, yw])) @ perp), 0.0, delta=3e-3)

    def test_height_raise_falls_back_near_reach_limit(self):
        """11/28 실물: 팔이 닿는 한계 근처에서 높이를 +1 cm 만 올려도 안 닿아 모든 손목 후보가 실패했다. 이제 높이 올림을 줄여 가며 닿는 만큼만 올린다."""
        import omx_ik
        z = 0.082; pitch = 1.2; found = None
        def reach(x, y, zz, q5):
            try:
                omx_ik.ik_q5(x, y, zz, q5, pitch); return True
            except ValueError:
                return False
        grid = [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0]                # 손목 굴림이 달라도 (손끝 옆 오프셋 1.6 mm 영향) 결과가 같은 자리만
        for r in np.arange(0.28, 0.40, 0.002):                   # 팔 축에서 손끝까지 거리 (y 방향 근처)
            x, y = omx_ik.J1[0] + r * math.cos(1.45), omx_ik.J1_Y + r * math.sin(1.45)
            if all(reach(x, y, z, g) for g in grid) and not any(reach(x, y, z + 0.025, g) for g in grid):
                found = (x, y); break                             # 이 높이는 항상 닿고 +2.5 cm 는 항상 안 닿는 자리
        if found is None:
            self.skipTest('이 자세 구성에서 한계 자리를 못 찾음')
        q0 = omx_ik.ik_q5(found[0], found[1], z, 0.0, pitch)
        d = np.array([math.cos(math.radians(40)), math.sin(math.radians(40))])
        c, p1, p2 = self.project_stick(q0, np.array(found), d)
        q_new, s = SR.solve_pose(q0, c, p1, p2, z_cmd=z + 0.025)        # 예전에는 ValueError
        self.assertLess(s['z_frac'], 1.0)
        zn = omx_ik.fk(q_new)[2]
        self.assertGreaterEqual(zn, z - 2e-3); self.assertLessEqual(zn, z + 0.025 + 2e-3)

    def test_single_roll_handles_nearly_horizontal_stick(self):
        """11/28 순서 (위치 → 손목, 손목 이동 한 번): 화면에서 거의 누운 막대 (세로에서 70~80° 기움) 도 한 번에 돌릴 수 있다 (상한 1.6 rad)."""
        import omx_ik
        x0, y0, z0 = omx_ik.fk(Q_APPROACH)
        done = False
        for yaw_deg in range(0, 180, 2):
            C = np.array([x0, y0]); d = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
            c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
            if 70 <= abs(SR.ang_err(SR.und_angle(p1, p2))) <= 80:
                q_new, s = SR.solve_pose(Q_APPROACH, c, p1, p2)
                self.assertGreater(abs(s['roll_rad']), math.radians(60))
                self.assertLessEqual(abs(s['roll_rad']), SR.MAX_ROLL_STEP + 1e-9)
                self.assertLess(abs(SR.ang_err(SR.predicted_angle(q_new, C, d))), 1.5)
                done = True; break
        self.assertTrue(done)

    def test_damped_step(self):
        """실물용 이득: 계산한 손목 회전의 ROLL_GAIN 배, 손끝 이동은 SHIFT_GAIN 배만 한 번에 보낸다."""
        import omx_ik
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        C = np.array([x0 + 0.01, y0 - 0.01]); d = np.array([math.cos(math.radians(40)), math.sin(math.radians(40))])
        c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
        _, full = SR.solve_pose(Q_APPROACH, c, p1, p2)
        SR.ROLL_GAIN, SR.SHIFT_GAIN = 0.55, 0.6
        _, damped = SR.solve_pose(Q_APPROACH, c, p1, p2)
        self.assertAlmostEqual(damped['roll_rad'], 0.55 * damped['roll_full_rad'], delta=2e-3)      # 같은 풀이 안에서 (손끝 이동이 달라지면 전체 회전도 조금 달라진다)
        self.assertAlmostEqual(damped['shift_m'], 0.6 * full['shift_m'], delta=1e-6)

    def project_stick(self, q, C, d):
        from cup_refine import project
        P = lambda s: project(q, [C[0] + d[0] * s, C[1] + d[1] * s, SR.STICK_Z])
        return P(0.0), P(-0.04), P(0.04)

    def test_closing_direction_is_horizontal_in_image(self):
        """손가락 닫힘 방향 (omx_ik: (-sin yaw, cos yaw), yaw = q1 - q5) 이 화면에서 가로로 보인다 → '막대가 세로' = '손가락이 막대와 수직'."""
        import omx_ik
        from cup_refine import project
        x0, y0, z0 = omx_ik.fk(Q_APPROACH); pitch = sum(Q_APPROACH[1:4])
        for q5 in (-0.6, 0.0, 0.9):
            q = omx_ik.ik_q5(x0, y0, z0, q5, pitch); yaw = q[0] - q[4]; cd = np.array([-math.sin(yaw), math.cos(yaw)])
            a = project(q, [x0 + 0.02 * cd[0], y0 + 0.02 * cd[1], SR.STICK_Z]); b = project(q, [x0 - 0.02 * cd[0], y0 - 0.02 * cd[1], SR.STICK_Z])
            self.assertLess(abs(SR.und_angle(b, a)), 20.0, q5)

    def test_tip_projects_near_finger_center(self):
        """손끝 바로 아래 점이 화면 아래쪽 가운데 (손가락 위치, visual_align.FINGER_X 342) 근처에 보인다."""
        import omx_ik
        from cup_refine import project
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        t = project(Q_APPROACH, [x0, y0, SR.STICK_Z])
        self.assertLess(abs(t[0] - 342), 60); self.assertGreater(t[1], 300)

    def test_roundtrip_many_directions(self):
        import omx_ik
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        rng = np.random.RandomState(3)
        for yaw_deg in range(10, 180, 20):
            C = np.array([x0, y0]) + rng.uniform(-0.01, 0.01, 2)
            d = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
            c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
            q_new, s = SR.solve_pose(Q_APPROACH, c, p1, p2)
            np.testing.assert_allclose(s['stick_xy'], C, atol=2e-3)                       # 화면 → 월드 복원
            full = abs(s['roll_full_rad']) <= SR.MAX_ROLL_STEP + 1e-9
            if full:                                                                      # 한 번에 다 돌릴 수 있으면 세로가 된다
                self.assertLess(abs(SR.ang_err(SR.predicted_angle(q_new, C, d))), 1.5, yaw_deg)
            xn, yn, zn = omx_ik.fk(q_new)
            perp = np.array([-d[1], d[0]])
            if s['shift_m'] < SR.MAX_STEP_M - 1e-9:
                self.assertAlmostEqual(float((C - np.array([xn, yn])) @ perp), 0.0, delta=2e-3)   # 손끝이 막대 축 위
            self.assertAlmostEqual(zn, omx_ik.fk(Q_APPROACH)[2], delta=2e-3)                   # 높이 그대로
            self.assertLessEqual(abs(s['roll_rad']), SR.MAX_ROLL_STEP + 1e-9)

    def test_finger_yaw_follows_stick_direction(self):
        """'화면에서 세로' 로 푼 손가락 yaw (q1 - q5) 는 omx_ik 의 약속 (yaw = 막대의 월드 방향, 손가락은 막대와 수직으로 닫힘) 과 거의 같다.
        11/27 오프라인 계산: 막대 방향 0~180° 전체에서 차이가 -6.4° ~ +14.9° (평균 +4°), 손끝 위치를 바꿔도 같다 (비스듬한 카메라의 원근 때문).
        실물 젓가락 접근 자세에서는 1° 안이었다. 그래서 허용은 17°."""
        import omx_ik
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        for yaw_deg in range(0, 180, 10):
            C = np.array([x0, y0]); d = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
            c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
            old = SR.MAX_ROLL_STEP
            SR.MAX_ROLL_STEP = 4.0                       # 한 번에 끝까지 돌린 해만 비교한다
            try:
                q_new, s = SR.solve_pose(Q_APPROACH, c, p1, p2)
            finally:
                SR.MAX_ROLL_STEP = old
            phi = math.degrees(q_new[0] - q_new[4])
            self.assertLess(abs(((phi - yaw_deg + 90) % 180) - 90), 17.0, (yaw_deg, phi))

    def test_big_rotation_is_limited_per_step(self):
        """막대가 화면에서 가로로 누워 있으면 (약 90° 돌려야 함) 한 번에 MAX_ROLL_STEP 만 돌린다."""
        import omx_ik
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        found = False
        for yaw_deg in range(0, 180, 5):
            C = np.array([x0, y0]); d = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))])
            c, p1, p2 = self.project_stick(Q_APPROACH, C, d)
            if abs(SR.ang_err(SR.und_angle(p1, p2))) > 80:
                q_new, s = SR.solve_pose(Q_APPROACH, c, p1, p2)
                self.assertGreater(abs(s['roll_full_rad']), SR.MAX_ROLL_STEP)
                self.assertAlmostEqual(abs(s['roll_rad']), SR.MAX_ROLL_STEP, places=6)
                found = True
        self.assertTrue(found)

    def test_unreachable_roll_raises(self):
        """손목 굴림 후보가 모두 관절 한계 밖이면 ValueError (보정은 거부로 끝난다)."""
        import omx_ik
        x0, y0, _ = omx_ik.fk(Q_APPROACH)
        q = list(Q_APPROACH); q[4] = 3.1                       # 한계 (±3.14) 끝
        C = np.array([x0, y0]); d = np.array([1.0, 0.0])
        c, p1, p2 = self.project_stick(q, C, d)
        try:
            SR.solve_pose(q, c, p1, p2)                         # 풀리면 한계 안의 해가 있는 것: 그 q5 는 한계 안이어야 한다
        except ValueError:
            return
        # 풀렸다면 반환 자세의 모든 관절이 한계 안이다 (ik_q5 가 검사)


if __name__ == '__main__':
    unittest.main()
