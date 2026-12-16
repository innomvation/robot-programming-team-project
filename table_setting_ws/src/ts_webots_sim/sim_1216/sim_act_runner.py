#!/usr/bin/env python3
"""[시뮬 전용] 실물 팔 쪽 두 부품을 한 프로세스로 흉내: 팔 데몬·손목 노드 (저장소 fake_arm_daemon.FakeArm 그대로) +
ACT 실행기 HTTP (ts_act_runner.py 자리, 기본 127.0.0.1:8765: /pick, /place, /job?id=, /stop).

실물 12/16 경로와 같게: ts_arm_bt_bridge.py 가 arm_bridge.yaml 의 act_objects (접시·컵·젓가락) 는 ACT /pick 으로 집고,
TS_ARM_BRIDGE_CFG ik_place_objects 는 /place (base_link x, y, yaw) 로 놓는다. 이 흉내는 그 요청을 받아
  - 집기 성공: 데몬 상태를 쥔 자세·그리퍼 닫힘으로 바꾸고, Webots 감독에 {"op": "pick"} → 식기가 LIMO 를 따라감
  - 놓기 성공: 그리퍼 엶·접기 자세, 지금 LIMO 참값 (/ts/sim/truth, 세상 틀 = map) ∘ base_link 놓을 점 → 세상 자리로
    {"op": "place"} → 식기가 식탁 위 그 자리에 나타남
시간: FAKE_ARM_TIME 배율 (DUR get 17 s, place 18.6 s 는 fake_arm_daemon 의 실물 값).
"""
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ts_task_manager', 'scripts'))
import fake_arm_daemon as fad  # noqa: E402

TABLE_TOP = float(os.environ.get('SIM_TABLE_TOP', '0.162'))   # raise_furniture.py 식탁 윗면
PORT = int(os.environ.get('SIM_ACT_PORT', '8765'))


class SimArm(fad.FakeArm):
    def __init__(self):
        super().__init__()
        self.jobs = {}
        self.truth = None
        self.item_pub = self.create_publisher(String, '/ts/sim/item_cmd', 10)
        self.create_subscription(String, '/ts/sim/truth', lambda m: setattr(self, 'truth', json.loads(m.data)), 10)
        self.held_item = None

    def item(self, **kw):
        self.item_pub.publish(String(data=json.dumps(kw)))
        self.log('SIM item %s' % json.dumps(kw))

    def start_job(self, kind, body):
        rid = body.get('id')
        with self.lk:
            if self.busy:
                return {'ok': False, 'why': 'busy'}
            self.busy = True
        self.jobs[rid] = {'state': 'running'}
        threading.Thread(target=self.run_job, args=(kind, rid, body), daemon=True).start()
        return {'ok': True, 'id': rid}

    def run_job(self, kind, rid, b):
        obj = b.get('obj')
        try:
            if kind == 'pick':
                def grasp():
                    self.q, self.g, self.grip_goal = list(fad.REACH_Q), fad.CLOSED, fad.CLOSED
                    self.item(op='pick', item=obj)
                    self.held_item = obj
                ok = self.run_motion('pick', 'act_pick', fad.DUR['get'], [(0.5, grasp), (0.8, lambda: setattr(self, 'q', list(fad.CARRY_Q)))])
                if ok:
                    oid = b.get('object_id')
                    if oid in self.objects:
                        self.objects[oid].update(state='held', where='gripper')
                    out = {'ok': True, 'held': True, 'closed': True, 'grip_pos': fad.CLOSED}
                else:
                    self.q = list(fad.FOLD_Q)
                    out = {'ok': False, 'held': None, 'closed': True, 'why': 'ACT 멈춤 (stop)'}
            else:
                where = {}

                def release():
                    self.g, self.grip_goal = fad.OPEN, fad.OPEN
                    L = (self.truth or {}).get('limo')
                    if L is None:
                        self.log('참값 LIMO 자세 없음 → 식기를 못 옮김', )
                        return
                    c, s = math.cos(L[2]), math.sin(L[2])
                    x, y = float(b['x']), float(b['y'])
                    where.update(x=L[0] + c * x - s * y, y=L[1] + s * x + c * y, z=TABLE_TOP, yaw=L[2] + float(b.get('yaw') or 0.0))
                    self.item(op='place', item=obj, **where)
                    self.held_item = None
                ok = self.run_motion('place', 'act_place', fad.DUR['place'], [(0.6, release)])
                self.q = list(fad.FOLD_Q)
                if ok:
                    for v in self.objects.values():
                        if v['state'] == 'held':
                            v.update(state='placed', where='table')
                    out = {'ok': True, 'released': True, 'grip_after': fad.OPEN, 'placed_world': where}
                else:
                    out = {'ok': False, 'released': self.g == fad.OPEN, 'why': 'IK 놓기 멈춤 (stop)'}
        except Exception as e:  # noqa: BLE001
            out = {'ok': False, 'why': repr(e)}
        with self.lk:
            self.busy = False
        self.jobs[rid] = {'state': 'done', 'result': out}
        self.log('ACT %s %s 끝: %s' % (kind, obj, json.dumps(out, ensure_ascii=False)))


def serve(arm):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, d):
            data = json.dumps(d, ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/job':
                rid = (parse_qs(u.query).get('id') or [''])[0]
                return self.reply(arm.jobs.get(rid, {'state': 'unknown'}))
            self.reply({'ok': True, 'busy': arm.busy})

        def do_POST(self):
            u = urlparse(self.path)
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}')
            arm.log('HTTP %s %s' % (u.path, json.dumps(body, ensure_ascii=False)))
            if u.path in ('/pick', '/place'):
                return self.reply(arm.start_job(u.path[1:], body))
            if u.path == '/stop':
                arm.stopped.set()
                return self.reply({'ok': True})
            self.reply({'ok': False, 'why': 'unknown path'})

    ThreadingHTTPServer(('127.0.0.1', PORT), H).serve_forever()


def main():
    rclpy.init()
    arm = SimArm()
    threading.Thread(target=serve, args=(arm,), daemon=True).start()
    arm.log('ACT 흉내 HTTP 127.0.0.1:%d' % PORT)
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(arm)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
