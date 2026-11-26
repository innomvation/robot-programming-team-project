#!/usr/bin/env python3
"""가짜 팔 (팔 데몬 + 손목 노드 흉내). 진짜 팔 쪽 JSON 약속을 그대로 말해서 ts_arm_bt_bridge.py 를 시험한다 (test_bridge.py).
약속 출처: rpt-demo feature/arm-phase-lean 의 arm_daemon.py (status·traj·stop) 와 wrist_vision_node.py (vision_req scan·get·place,
/ts/arm/vision 5 Hz 되풀이, vision_events, /ts/arm/objects 2 Hz). 진짜 팔처럼 일하는 중에 온 요청은 거절하고 PROTOCOL 줄을 남긴다.

환경 변수 (시간은 FAKE_ARM_TIME 배율, 기본 0.15):
  FAKE_ARM_STOCK="cup:2"        식기함 위 물체 개수 (기본 물건마다 2). 모두 지금 자리에서 닿음 (reach ok)
  FAKE_ARM_ALARM_DURING=get     그 명령 (scan|get|place) 중간에 경보 (alarm.state=alarm, temp_stop). 경보는 사람 확인 전까지 남음
  FAKE_ARM_BUSY_AFTER_SCAN_S=2  scan 결과를 낸 뒤에도 팔이 N 초 더 busy (11/23 실물: 결과 뒤 접는 동안 busy)
  FAKE_ARM_PLACE_UNREACHABLE=1  place 를 IK 가 거부 (진짜 visual_req.table_place 의 ValueError '팔이 안 닿음'), 움직이지 않음
  FAKE_ARM_NEED_MOVE="0.30:0.13:1"  처음 N 번의 get 은 안 닿음 (need_move, target_base_xy = [x, y]). 이때 scan 은 실물 접시처럼
                                물체 xyz·reach 를 안 준다 (11/26 실물 2차: 접시는 reach 를 안 셈, 목록 위치 없음)
  FAKE_ARM_OBJ_XYZ="0.30:0.0"   scan 이 내는 물체 위치 (odom, 기본 0.2:0.3+…). 예측은 안 닿는 자리지만 get 은 성공 (예측으로 떠나지 않는지 시험)
  FAKE_ARM_GET_NOT_FOUND=1      get 이 내려가기 전에 실패 (11/26 실물: "전체 보기에서 plate#1 를 … 못 찾음", error 9). 그리퍼 목표는 닫힘 (-0.14) 그대로
  FAKE_ARM_G0=0.35              처음 그리퍼 값 (반쯤 열림이면 scan 이 진짜처럼 거부). /ts/arm/run "G g ramp" 로 바뀜
  FAKE_ARM_ODOM=/fake_arm/odom  이 이름으로 odom (원점) 을 내고, /ts/localizer/map_to_odom 도 원점으로 낸다 (다리의 map 자리용)
기록 줄: "MOTION 시작|정지 <find|pick|place|fold>#N t=..." (bt_test_cases 와 같은 꼴), "REQ <cmd>", "STOP", "PROTOCOL <위반>".
"""
import itertools
import json
import os
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String

T = float(os.environ.get('FAKE_ARM_TIME', '0.15'))
DUR = {'scan': 14.0, 'get': 17.0, 'place': 18.6, 'fold': 6.0}
FOLD_Q = [0.0, -0.798, 0.983, 0.939, 0.0]
CARRY_Q = [0.0, -1.2, 0.5, 1.4, 0.0]
REACH_Q = [0.3, 0.2, 0.3, 0.9, 0.0]
OPEN, CLOSED = 0.0184, 0.35
KIND = {'cup': 'paper_cup', 'plate': 'plate', 'spoon': 'spoon', 'chopsticks': 'chopsticks'}
STOCK = {k: int(v) for k, v in (x.split(':') for x in os.environ.get('FAKE_ARM_STOCK', '').split(',') if ':' in x)}
ALARM_DURING = os.environ.get('FAKE_ARM_ALARM_DURING', '')
BUSY_AFTER_SCAN = float(os.environ.get('FAKE_ARM_BUSY_AFTER_SCAN_S', '0') or 0)
_nm = os.environ.get('FAKE_ARM_NEED_MOVE', '').split(':')
NEED_MOVE = {'xy': [float(_nm[0]), float(_nm[1])], 'left': int(_nm[2]) if len(_nm) > 2 else 1} if len(_nm) >= 2 else None
_ids = itertools.count(1)


class FakeArm(Node):
    def __init__(self):
        super().__init__('fake_arm_daemon')
        cb = ReentrantCallbackGroup()
        self.lk = threading.Lock()
        self.q, self.g, self.grip_goal = list(FOLD_Q), float(os.environ.get('FAKE_ARM_G0', OPEN)), OPEN
        self.busy = False
        self.alarm = {'state': 'ok', 'reasons': []}
        self.last_result, self.ros_run_id = None, None
        self.vis = {'id': None, 'ok': True, 'note': 'ready', 't': time.time()}
        self.objects = {}            # id → {kind, state, where, xyz}
        self.stopped = threading.Event()
        self.alarm_done = False
        self.st_pub = self.create_publisher(String, '/ts/arm/status', 10)
        self.vis_pub = self.create_publisher(String, '/ts/arm/vision', 10)
        self.ev_pub = self.create_publisher(String, '/ts/arm/vision_events', 20)
        self.obj_pub = self.create_publisher(String, '/ts/arm/objects', 10)
        self.create_subscription(String, '/ts/arm/vision_req', self.on_req, 10, callback_group=cb)
        self.create_subscription(String, '/ts/arm/traj', self.on_traj, 10, callback_group=cb)
        self.create_subscription(Empty, '/ts/arm/stop', self.on_stop, 10, callback_group=cb)
        self.create_subscription(String, '/ts/arm/run', self.on_run, 10, callback_group=cb)
        self.create_timer(0.2, self.tick, callback_group=cb)
        self.create_timer(0.5, self.pub_objects, callback_group=cb)
        odom = os.environ.get('FAKE_ARM_ODOM')
        if odom:
            self.od_pub = self.create_publisher(Odometry, odom, 10)
            self.m2o_pub = self.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
            self.create_timer(0.1, self.pub_pose, callback_group=cb)
        self.get_logger().info(f'가짜 팔 준비 (시간 x{T}, 경보 {ALARM_DURING or "없음"}, scan 뒤 busy {BUSY_AFTER_SCAN} s)')

    def log(self, text):
        self.get_logger().info(text)

    def motion(self, ev, kind, gid, extra=''):
        self.log(f'MOTION {ev} {kind}#{gid} t={time.time():.3f} {extra}')

    def pub_pose(self):
        o = Odometry()
        o.header.frame_id, o.pose.pose.orientation.w = 'odom', 1.0
        self.od_pub.publish(o)
        p = PoseStamped()
        p.header.frame_id, p.pose.orientation.w = 'map', 1.0
        self.m2o_pub.publish(p)

    def status(self):
        return {'ok': True, 'code': 0, 'alive': True, 'busy': self.busy, 'locked': False, 'lock_reasons': [], 'enabled': True,
                'alarm': dict(self.alarm), 'q': [round(v, 4) for v in self.q], 'g': round(self.g, 4), 'grip_goal': self.grip_goal,
                'ros_run_id': self.ros_run_id, 'last_result': self.last_result}

    def tick(self):
        self.st_pub.publish(String(data=json.dumps(self.status())))
        self.vis_pub.publish(String(data=json.dumps(self.vis, ensure_ascii=False)))

    def pub_objects(self):
        if self.objects:
            self.obj_pub.publish(String(data=json.dumps({'t': time.time(), 'objects': [dict(v, id=k) for k, v in self.objects.items()]})))

    def emit(self, rid, phase, **kw):
        self.ev_pub.publish(String(data=json.dumps(dict(kw, id=rid, phase=phase, t=time.time()), ensure_ascii=False)))

    def on_stop(self, _m):
        self.log('STOP')
        self.stopped.set()

    # ---------------------------------------------------------------- 손목 노드
    def on_req(self, m):
        req = json.loads(m.data)
        self.log('REQ %s %s' % (req.get('cmd'), json.dumps(req, ensure_ascii=False)))
        with self.lk:
            if self.busy or self.vis.get('ok') is None:
                self.log('PROTOCOL 일하는 중에 vision_req 를 받음 (%s)' % req.get('cmd'))
                self.emit(req.get('id'), 'refused', why='busy')
                return
            if self.alarm['state'] != 'ok':
                self.log('PROTOCOL 경보 중에 vision_req 를 받음 (%s)' % req.get('cmd'))
            self.busy = True
            self.vis = {'id': req.get('id'), 'cmd': req.get('cmd'), 'ok': None, 'note': 'working', 't': time.time()}
        threading.Thread(target=self.serve, args=(req,), daemon=True).start()

    def run_motion(self, kind, cmd, dur, at=None):
        """dur 동안 움직임. 멈춤 또는 경보면 False. at = [(비율, 함수)] 중간에 할 일."""
        gid = next(_ids)
        self.motion('시작', kind, gid, cmd)
        self.stopped.clear()
        t0, at = time.time(), sorted(at or [], key=lambda x: x[0])
        while time.time() - t0 < dur * T:
            fr = (time.time() - t0) / (dur * T)
            while at and fr >= at[0][0]:
                at.pop(0)[1]()
            if ALARM_DURING == cmd and not self.alarm_done and fr >= 0.5:
                self.alarm_done = True
                self.alarm = {'state': 'alarm', 'reasons': ['temp_stop dxl12 56C (가짜)']}
                self.log('경보 (가짜): dxl12 56C → 데몬이 궤적을 멈춤')
                self.motion('정지', kind, gid, '(경보로 멈춤)')
                return False
            if self.stopped.is_set():
                self.motion('정지', kind, gid, '(stop 받음)')
                time.sleep(0.3 * T)
                return False
            time.sleep(0.02)
        self.motion('정지', kind, gid, '(끝)')
        return True

    def serve(self, req):
        cmd, rid, obj = req.get('cmd'), req.get('id'), req.get('object')
        out = {'id': rid, 'cmd': cmd}
        busy_more = 0.0
        if cmd == 'scan' and 0.2 < self.g < 0.55:
            out.update(ok=False, why='그리퍼 %.2f: 무언가 쥐고 있음 → 쥔 채 전체 보기로 가지 않음' % self.g)
        elif cmd == 'scan':
            ok = self.run_motion('find', 'scan', DUR['scan'])
            if ok:
                for o in req.get('objects') or []:
                    for k in range(STOCK.get(o, 2)):
                        i = '%s#%d' % (KIND.get(o, o), k + 1)
                        if self.objects.get(i, {}).get('state') not in ('held', 'placed'):
                            xy = [float(v) for v in os.environ['FAKE_ARM_OBJ_XYZ'].split(':')] if os.environ.get('FAKE_ARM_OBJ_XYZ') \
                                else [0.2, 0.3 + 0.05 * k]
                            self.objects[i] = {'kind': KIND.get(o, o), 'state': 'seen', 'where': 'holder', 'frame': 'odom',
                                               'xyz': [xy[0], xy[1] + 0.05 * k * bool(os.environ.get('FAKE_ARM_OBJ_XYZ')), 0.17]}
                if NEED_MOVE:                     # 실물 접시처럼 목록 위치·reach 없음
                    for v in self.objects.values():
                        v.pop('xyz', None)
                seen = sorted(i for i, v in self.objects.items() if v['state'] == 'seen')
                out.update(ok=True, counts={o: sum(1 for i in seen if i.startswith(KIND.get(o, o))) for o in req.get('objects') or []},
                           seen=seen, reach={} if NEED_MOVE or os.environ.get('FAKE_ARM_OBJ_XYZ') else {i: {'ok': True, 'along_x_m': 0.0, 'along_x_to_taught_m': 0.01} for i in seen},
                           view={'side': req.get('side'), 'board_bearing_deg': req.get('board_bearing_deg')})
                busy_more = BUSY_AFTER_SCAN
            else:
                out.update(ok=False, why='scan 멈춤')
        elif cmd == 'get':
            oid = req.get('object_id')
            o = self.objects.get(oid) if oid else None
            if oid and (o is None or o['state'] != 'seen'):
                out.update(ok=False, held=False, why='모르는 물체 id %s' % oid)
            elif os.environ.get('FAKE_ARM_GET_NOT_FOUND') == '1' and not getattr(self, 'nf_done', False):
                self.nf_done = True
                self.grip_goal = -0.14                 # 실물처럼 앞 일에서 닫힌 그리퍼 목표가 남아 있음
                time.sleep(0.3)
                out.update(ok=False, held=None, why='전체 보기에서 %s 를 지난 자리 6 cm 안에서 못 찾음 (가짜)' % oid)
            elif NEED_MOVE and NEED_MOVE['left'] > 0:
                NEED_MOVE['left'] -= 1
                time.sleep(0.3)
                out.update(ok=False, held=False, why='쥐기 길을 못 만듦 (팔이 안 닿음): 손끝을 0.192 m 옮긴 자세를 못 만듦 (가짜)',
                           need_move={'target_base_xy': NEED_MOVE['xy'], 'from_joint1_m': 0.476, 'closer_m': 0.146, 'along_x_to_taught_m': 0.106})
            else:
                def grasp():
                    self.q, self.g, self.grip_goal = list(REACH_Q), CLOSED, CLOSED
                    self.emit(rid, 'held', held=True, grip=CLOSED)

                def carry():
                    self.q = list(CARRY_Q)
                    self.emit(rid, 'grasped', held=True)
                ok = self.run_motion('pick', 'get', DUR['get'], [(0.5, grasp), (0.8, carry)])
                if ok:
                    if o is not None:
                        o.update(state='held', where='gripper')
                    out.update(ok=True, held=True, grip_pos=CLOSED, path='overview')
                else:
                    self.q = list(FOLD_Q)        # 데몬: 멈춘 뒤 스스로 접음 (그리퍼 목표는 그대로)
                    out.update(ok=False, held=None, why='traj 멈춤 (경보 또는 stop)')
        elif cmd == 'place' and os.environ.get('FAKE_ARM_PLACE_UNREACHABLE') == '1':
            out.update(ok=False, why="ValueError('놓을 점 (%.3f, %.3f, 높이 0.200) 에 팔이 안 닿음')" % (req.get('x', 0), req.get('y', 0)))
        elif cmd == 'place':
            def release():
                self.g, self.grip_goal = OPEN, OPEN
                self.emit(rid, 'released', grip=OPEN)
            ok = self.run_motion('place', 'place', DUR['place'], [(0.6, release)])
            self.q = list(FOLD_Q)
            if ok:
                for v in self.objects.values():
                    if v['state'] == 'held':
                        v.update(state='placed', where='table')
                self.emit(rid, 'clear')
                out.update(ok=True, placed={'x': req.get('x'), 'y': req.get('y')}, grip_after=OPEN)
            else:
                out.update(ok=False, why='traj 멈춤 (경보 또는 stop)')
        else:
            out.update(ok=False, why='가짜 팔은 %s 를 모름' % cmd)
        if busy_more > 0:
            self.vis = dict(out, t=time.time())
            self.log(f'scan 결과 뒤 팔이 {busy_more:g} s 더 busy (접는 중)')
            time.sleep(busy_more)
        with self.lk:
            self.busy = False
            self.vis = dict(out, t=time.time())

    def on_run(self, m):
        r = json.loads(m.data)
        self.log('REQ run %s' % json.dumps(r))
        with self.lk:
            if self.busy:
                self.log('PROTOCOL 일하는 중에 run 을 받음')
                self.last_result = {'id': r.get('id'), 'ok': False, 'code': 2, 'why': 'busy'}
                return
            self.busy, self.ros_run_id = True, r.get('id')
        parts = (r.get('seq') or '').split()
        time.sleep(0.3)
        ok = len(parts) >= 2 and parts[0] == 'G'
        if ok:
            self.g = self.grip_goal = float(parts[1])
        with self.lk:
            self.busy = False
            self.last_result = {'id': r.get('id'), 'kind': 'run', 'ok': ok, 'code': 0 if ok else 3}

    # ---------------------------------------------------------------- 팔 데몬 traj (접기)
    def on_traj(self, m):
        tr = json.loads(m.data)
        self.log('REQ traj %s' % json.dumps(tr))
        with self.lk:
            if self.busy:
                self.log('PROTOCOL 일하는 중에 traj 를 받음')
                self.last_result = {'id': tr.get('id'), 'ok': False, 'code': 2, 'why': 'busy'}
                return
            if self.alarm['state'] != 'ok':
                self.log('PROTOCOL 경보 중에 traj 를 받음')
                self.last_result = {'id': tr.get('id'), 'ok': False, 'code': 2, 'why': '경보'}
                return
            self.busy, self.ros_run_id = True, tr.get('id')

        def go():
            ok = self.run_motion('fold', 'traj', DUR['fold'])
            self.q = list(FOLD_Q)
            with self.lk:
                self.busy = False
                self.last_result = {'id': tr.get('id'), 'kind': 'traj', 'ok': ok, 'code': 0 if ok else 4}
        threading.Thread(target=go, daemon=True).start()


def main():
    rclpy.init()
    n = FakeArm()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
