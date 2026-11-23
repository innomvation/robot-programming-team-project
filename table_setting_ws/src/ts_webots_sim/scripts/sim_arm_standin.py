#!/usr/bin/env python3
"""[시뮬 전용 팔 대역 - 진짜 팔 제어 아님] 실행기(demo_runner)가 쓰는 팔 입구를 Webots 참값으로 흉내 낸다.

진짜 팔(OMX-F, feature/arm-daemon 의 wrist_vision_node)은 팀원 담당이라 여기서는 만들지 않는다. 팔 관절은 움직이지 않고,
물건은 감독(demo_sim_supervisor.py)이 손끝에 붙였다가 식탁 위에 내려놓는다. 판단 규칙은 가짜 세상 팔(test_demo_fake.py
FakeIO.reach_of / arm_req_v2)과 같다:
  reach ok = 물건이 LIMO 앞뒤로 가르친 자리(TAUGHT_X) ± ARM_REACH, 옆 REACH_Y 안, LIMO 가 식기함 옆면과 4° 안
  along_x_m = ok 면 0, 옆으로 멀면 None, 아니면 앞뒤로 옮길 양

입구 (실물 팔과 같은 토픽·형식, demo_runner.RosIO):
  /ts/arm/vision_req (String JSON) {id, cmd: scan | get {object_id} | place {x, y, z_top, ...}}
  /ts/arm/vision     결과 {id, cmd, ok, held, why, seen, reach, need_move}
  /ts/arm/vision_events  {id, phase: held|grasped|clear|released}
  /ts/arm/objects    2 Hz {objects: [{id, kind, state, where, xyz (odom 틀, scan 뒤)}]}
  /ts/arm/status     5 Hz {busy, enabled, locked, alarm, q, g, grip_goal, last_result} - q 는 Webots /joint_states 팔 관절 (실행기 arm_drive_check 가 주행 자세를 봄)
  /ts/arm/traj       {id, waypoints: [{q, t}]} -> Webots 팔 컨트롤러로 (실행기 주행 시작 접기), 도착까지 busy
  /ts/arm/stop       (받으면 하던 일 취소)
시간: SIM_ARM_SCAN_S (기본 3), SIM_ARM_GET_S (6), SIM_ARM_PLACE_S (6) - 실물(14~18 s)보다 짧게 해서 보기 좋게.
"""
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import demo_sim_common as C  # noqa: E402

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Empty, String  # noqa: E402

ARM_REACH = float(os.environ.get('SIM_ARM_REACH', '0.05'))
TAUGHT_X = float(os.environ.get('SIM_ARM_TAUGHT_X', '0.0'))
REACH_Y = float(os.environ.get('SIM_ARM_REACH_Y', '0.30'))
PLACE_R = float(os.environ.get('SIM_ARM_PLACE_R', '0.40'))     # 놓기: LIMO 가운데에서 이 안 (팔 길이)
T_SCAN = float(os.environ.get('SIM_ARM_SCAN_S', '3'))
T_GET = float(os.environ.get('SIM_ARM_GET_S', '6'))
T_PLACE = float(os.environ.get('SIM_ARM_PLACE_S', '6'))
G_OPEN = 0.0184     # 실물 그리퍼 열림 (쉼) g, 11/23 15:00 실측 /ts/arm/status
G_HELD = 0.008      # 쥔 동안 g (실물 확인 필요, 열림에서 멀기만 하면 됨)
IDS = {it: '%s#1' % C.ITEMS[it]['kind'] for it in C.ORDER}
ITEM_OF = {v: k for k, v in IDS.items()}


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Arm:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node('ts_sim_arm_standin')
        self.vis = self.n.create_publisher(String, '/ts/arm/vision', 10)
        self.evp = self.n.create_publisher(String, '/ts/arm/vision_events', 50)
        self.objp = self.n.create_publisher(String, '/ts/arm/objects', 10)
        self.stp = self.n.create_publisher(String, '/ts/arm/status', 10)
        self.cmd = self.n.create_publisher(String, '/ts/sim/cmd', 10)
        self.n.create_subscription(String, '/ts/arm/vision_req', self.on_req, 10)
        self.n.create_subscription(Empty, '/ts/arm/stop', self.on_stop, 10)
        self.n.create_subscription(String, '/ts/sim/truth', lambda m: setattr(self, 'truth', json.loads(m.data)), 10)
        self.n.create_subscription(String, '/ts/sim/event', self.on_sim_ev, 10)
        self.n.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.n.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.n.create_subscription(String, '/ts/arm/traj', self.on_traj, 10)
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        self.JT, self.JTP = JointTrajectory, JointTrajectoryPoint
        self.armp = self.n.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.last_result = None        # 실물 데몬 status.last_result 처럼 마지막 결과 {id, cmd, ok, held, why}
        self.truth, self.odom = None, None
        self.q = None                  # 팔 관절 joint1..5 (Webots 참값)
        self.busy, self.gen = False, 0
        self.scanned = False           # 첫 scan 전에는 목록에 자리(xyz)가 없음 (가짜 팔과 같음)
        self.held = None
        self.last_vis = None
        self.n.create_timer(0.2, self.pub_status)
        self.n.create_timer(0.5, self.pub_objects)
        self.log = self.n.get_logger()

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_q(p.orientation))

    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        if all('joint%d' % i in d for i in range(1, 6)):
            self.q = [round(float(d['joint%d' % i]), 4) for i in range(1, 6)]

    def on_sim_ev(self, m):
        d = json.loads(m.data)
        if d.get('ev') == 'layout_done':     # 새 에피소드: 팔 기억 지움
            self.scanned, self.held, self.busy, self.last_result = False, None, False, None
            self.gen += 1

    def on_stop(self, _m):
        self.gen += 1
        self.busy = False

    def pub_status(self):
        # 실물 데몬과 같은 필드 (enabled·locked·alarm·q·g·grip_goal·last_result). 시뮬은 경보 값이 없음 = unknown (실물 데몬도 값이 안 오면 unknown)
        # g: 실물 쉼 (열림) 0.0184 (11/23 15:00 실측). 물건은 감독이 손끝에 붙이므로 그리퍼 관절은 안 움직임 -> 쥔 동안만 닫힘 값 G_HELD
        # grip_goal: 실물 데몬은 그리퍼 명령 전 null. q: Webots /joint_states 팔 관절 (참값)
        self.stp.publish(String(data=json.dumps({'busy': self.busy, 'sim_standin': True, 'enabled': True, 'locked': False, 'lock_reasons': [],
                                                 'alarm': {'state': 'unknown', 'reasons': []}, 'q': self.q,
                                                 'g': G_HELD if self.held else G_OPEN, 'grip_goal': None, 'last_result': self.last_result})))
        if self.last_vis is not None:          # 결과는 늦게 붙은 구독자도 받게 다시 (실물 노드도 마지막 결과를 계속 냄)
            self.vis.publish(String(data=json.dumps(self.last_vis, ensure_ascii=False)))

    def objects(self):
        T = self.truth
        if T is None:
            return []
        Tw = C.compose(self.odom, C.inv(T['limo'])) if (self.odom and self.scanned) else None
        out = []
        for it in C.ORDER:
            o = T['items'][it]
            if abs(o['xyz'][0]) > 30:          # 이번 에피소드에 없는 물건
                continue
            st = {'holder': ('seen', 'holder'), 'gripper': ('held', 'gripper'), 'table': ('placed', 'table')}[o['state']]
            d = {'id': IDS[it], 'kind': C.ITEMS[it]['kind'], 'state': st[0], 'where': st[1]}
            if Tw is not None:
                d['xyz'] = list(C.compose(Tw, (o['xyz'][0], o['xyz'][1], 0.0))[:2]) + [0.17]
            out.append(d)
        return out

    def pub_objects(self):
        if self.truth is not None:
            self.objp.publish(String(data=json.dumps({'objects': self.objects(), 'sim_standin': True})))

    def hold_yaw_err(self):
        T = self.truth
        d = C.wrap(T['limo'][2] - T['holder'][2])
        return math.degrees(min(abs(C.wrap(d - k * math.pi / 2)) for k in range(4)))

    def reach_of(self, xy):
        T = self.truth
        rel = C.compose(C.inv(T['limo']), (xy[0], xy[1], 0.0))
        dx, y = rel[0] - TAUGHT_X, abs(rel[1])
        ok = abs(dx) <= ARM_REACH and y <= REACH_Y and self.hold_yaw_err() <= 4.0
        out = {'ok': bool(ok), 'along_x_to_taught_m': round(dx, 3), 'side_m': round(y, 3)}
        out['along_x_m'] = 0.0 if ok else (None if y > REACH_Y else round(dx - math.copysign(ARM_REACH - 0.005, dx), 3))
        return out

    def emit(self, rid, ph, at, gen, **kw):
        def f():
            time.sleep(at)
            if gen == self.gen:
                self.evp.publish(String(data=json.dumps(dict({'id': rid, 'phase': ph, 't': time.time()}, **kw))))
                if ph == 'clear':
                    self.busy = False
                    self.pub_status()
        threading.Thread(target=f, daemon=True).start()

    def finish(self, res, T, gen, after=None):
        def f():
            time.sleep(T)
            if gen != self.gen:
                return
            if after:
                after()
            self.busy = False
            self.pub_status()                  # 결과보다 먼저 '안 바쁨' (실행기가 결과를 받자마자 주행하므로)
            self.last_vis = res
            self.last_result = {k: res.get(k) for k in ('id', 'cmd', 'ok', 'held', 'why')}
            self.vis.publish(String(data=json.dumps(res, ensure_ascii=False)))
            self.log.info('[팔 대역] %s %s: %s' % (res['cmd'], res.get('object_id', ''), 'ok' if res.get('ok') else res.get('why')))
        threading.Thread(target=f, daemon=True).start()

    def on_traj(self, m):
        """실물 데몬 /ts/arm/traj {id, waypoints: [{q, t}], ...} 처럼: Webots 팔 컨트롤러로 보내고 도착 (또는 t + 5 s) 까지 busy.
        실행기 주행 시작 접기 (arm.fold_on_start) 가 시뮬에서도 실물처럼 돈다."""
        try:
            req = json.loads(m.data)
            wps = [w for w in (req.get('waypoints') or []) if len(w.get('q') or []) >= 5]
        except (ValueError, AttributeError):
            return
        if not wps:
            return
        from builtin_interfaces.msg import Duration
        jt = self.JT()
        jt.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        tt = 0.0
        for w in wps:
            tt += float(w.get('t', 2.0))
            pt = self.JTP()
            pt.positions = [float(x) for x in w['q'][:5]]
            pt.time_from_start = Duration(sec=int(tt), nanosec=int((tt % 1) * 1e9))
            jt.points.append(pt)
        self.gen += 1
        gen, goal = self.gen, [float(x) for x in wps[-1]['q'][:5]]
        self.busy = True
        self.armp.publish(jt)
        self.log.info('[팔 대역] traj %s -> %s (%.1f s)' % (req.get('id'), goal, tt))

        def f():
            t0 = time.time()
            while time.time() - t0 < tt + 5.0 and gen == self.gen:
                q = self.q
                if time.time() - t0 > 0.5 and q and max(abs(q[i] - goal[i]) for i in range(5)) < 0.05:
                    break
                time.sleep(0.1)
            if gen == self.gen:
                q = self.q
                ok = bool(q) and max(abs(q[i] - goal[i]) for i in range(5)) < 0.05
                self.last_result = {'id': req.get('id'), 'cmd': 'traj', 'ok': ok, 'held': bool(self.held), 'why': None if ok else '자세에 못 감'}
                self.busy = False
                self.pub_status()
        threading.Thread(target=f, daemon=True).start()

    def sim(self, **kw):
        self.cmd.publish(String(data=json.dumps(kw)))

    def on_req(self, m):
        try:
            req = json.loads(m.data)
        except ValueError:
            return
        rid, cmd = req.get('id'), req.get('cmd')
        self.log.info('[팔 대역] 요청 %s' % json.dumps(req, ensure_ascii=False))
        if self.truth is None:
            return self.finish({'id': rid, 'cmd': cmd, 'ok': False, 'why': 'sim 참값 없음'}, 0.5, self.gen)
        self.gen += 1
        gen = self.gen
        self.busy = True
        T = self.truth
        if cmd == 'scan':
            seen = [it for it in C.ORDER if T['items'][it]['state'] == 'holder' and abs(T['items'][it]['xyz'][0]) < 30]
            reach = {IDS[it]: self.reach_of(T['items'][it]['xyz']) for it in seen}
            res = {'id': rid, 'cmd': 'scan', 'ok': True, 'seen': [IDS[it] for it in seen], 'reach': reach,
                   'counts': {C.ITEMS[it]['kind']: 1 for it in seen}, 'sim_standin': True}
            self.log.info('[팔 대역] scan reach %s' % {k: (v['ok'], v['along_x_m'], v['side_m']) for k, v in reach.items()})
            return self.finish(res, T_SCAN, gen, after=lambda: setattr(self, 'scanned', True))
        if cmd in ('get', 'pick'):
            oid = req.get('object_id') or IDS.get(req.get('object'), '')
            it = ITEM_OF.get(oid)
            res = {'id': rid, 'cmd': cmd, 'object_id': oid, 'ok': False, 'held': False, 'sim_standin': True}
            if it is None or T['items'][it]['state'] != 'holder':
                res['why'] = '모르는 물체 id %s' % oid
                return self.finish(res, 1.0, gen)
            r = self.reach_of(T['items'][it]['xyz'])
            if not r['ok']:
                res['why'] = '팔이 닿지 않음 (sim 대역)'
                res['need_move'] = {'along_x_m': r['along_x_m'], 'along_x_to_taught_m': r['along_x_to_taught_m'],
                                    'target_base_xy': list(C.compose(C.inv(T['limo']), (T['items'][it]['xyz'][0], T['items'][it]['xyz'][1], 0.0))[:2])}
                return self.finish(res, 2.0, gen)
            res.update(ok=True, held=True, why=None)
            self.held = it
            threading.Timer(0.5 * T_GET, lambda: gen == self.gen and self.sim(op='item', name=it, do='attach')).start()
            for ph, at in (('held', 0.6), ('grasped', 0.75), ('clear', 0.8)):
                self.emit(rid, ph, at * T_GET, gen, held=True)
            return self.finish(res, T_GET, gen)
        if cmd == 'place':
            it = self.held or req.get('object')
            res = {'id': rid, 'cmd': 'place', 'ok': False, 'sim_standin': True}
            x, y = float(req.get('x', 0.0)), float(req.get('y', 0.0))
            w = C.compose(tuple(T['limo']), (x, y, 0.0))
            tc, tyaw = T['table'][:2], T['table'][2]
            if it is None or it not in C.ITEMS:
                res['why'] = '쥔 물건 없음'
                return self.finish(res, 1.0, gen)
            if math.hypot(x, y) > PLACE_R:
                res['why'] = '놓을 점이 팔 밖 (%.2f m)' % math.hypot(x, y)
                return self.finish(res, 1.0, gen)
            if not C.in_rect(w, tc, tyaw, C.TABLE['top'], margin=0.02):
                res['why'] = '놓을 점이 식탁 위가 아님'
                return self.finish(res, 1.0, gen)
            res.update(ok=True, why=None, held=False)
            self.held = None
            z = float(req.get('z_top', C.TABLE['top_z']))
            # 방향: 요청 yaw (LIMO 틀, 실행기가 자리 변 기준으로 계산) 그대로 -> 세상 yaw. 없으면 LIMO 방향 (예전 요청)
            wyaw = C.wrap(T['limo'][2] + float(req.get('yaw', 0.0)))
            res['placed_yaw_world'] = round(wyaw, 4)
            threading.Timer(0.55 * T_PLACE, lambda: gen == self.gen and self.sim(op='item', name=it, do='place', xy=[w[0], w[1]], z=z,
                                                                                  yaw=wyaw)).start()
            self.emit(rid, 'released', 0.55 * T_PLACE, gen)
            self.emit(rid, 'clear', 0.75 * T_PLACE, gen)
            return self.finish(res, T_PLACE, gen)
        return self.finish({'id': rid, 'cmd': cmd, 'ok': False, 'why': 'sim 대역이 모르는 명령 %s' % cmd}, 0.5, gen)


def main():
    a = Arm()
    try:
        rclpy.spin(a.n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
