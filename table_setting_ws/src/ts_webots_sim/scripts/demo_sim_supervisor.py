#!/usr/bin/env python3
"""[시뮬 전용] Webots 실행기 시연 감독 (supervisor). 실물에는 없는 것: 참값을 알고 물건·사람·가구를 손으로 옮기는 역할.

  webots-controller --robot-name=ts_demo_sup demo_sim_supervisor.py     (run_webots_demo.sh 가 띄움)

받는 것 /ts/sim/cmd (std_msgs/String JSON, op 별)
  {"op": "layout", "id": n, "start": [x,y,yaw], "holder": [x,y,yaw], "table": [x,y,yaw], "items": {"plate": [x,y], ...}}
        LIMO 를 출발 자세로 옮기고(물리 초기화) 가구·물건을 놓는다. 사람은 치움. 끝나면 /ts/sim/event {"ev":"layout_done","id":n}
  {"op": "item", "name": "cup", "do": "attach"}               물건을 그리퍼(OMX link5 손끝)에 붙임 (팔 대역이 get 성공 때)
  {"op": "item", "name": "cup", "do": "place", "xy": [x,y], "z": 0.162}   물건을 세상 (x,y) 윗면 z 에 내려놓음 (팔 대역 place)
  {"op": "item", "name": "cup", "do": "back"}                 (집기 실패 등) 붙인 물건을 원래 자리로
  {"op": "person", "k": 1, "path": [[x,y],...], "speed": 0.6}  사람 k 가 경로를 따라 걷기. 끝나면 치움 (멀리)
내는 것
  /ts/sim/truth (String JSON, 10 Hz): {t, limo [x,y,yaw], holder, table, items {name: {xyz, state}}, people [[x,y] | null],
        clear_min (이번 배치 뒤 LIMO 몸-가구 최소 거리), person_min (LIMO 몸-사람 다리 최소), person_wait_s}
  /ts/sim/event: layout_done, person_done, person_wait (사람이 LIMO 앞에서 멈춤)
사람은 예의 바른 보행자: LIMO 몸 0.45 m 안으로 들어가게 되면 멈춰 기다리고, 6 s 넘게 막히면 왔던 길로 돌아간다 (가구는 경로를 고를 때 피함).
"""
import json
import math
import random
import os
import subprocess
import sys

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import demo_sim_common as C  # noqa: E402

import rclpy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

TOOL = (0.09193, -0.0016, 0.0)        # end_effector_link in link5 (OMX-F URDF, grasp_probe.py)
PARK = {1: (9.0, 9.0), 2: (9.0, -9.0)}
LEG_R = 0.065
PED_Z = 1.27        # Pedestrian 원점 높이 (gen_demo_world.PED_Z)
GAIT = ('leftLegAngle', 'rightLegAngle', 'leftLowerLegAngle', 'rightLowerLegAngle', 'leftArmAngle', 'rightArmAngle')


def yaw_of_rot(R):
    return math.atan2(R[3], R[0])


def clutter_gap(nm, q, body):
    """LIMO 몸 다각형 - 헷갈리는 물체 (gen_demo_world.clutter 와 같은 모양) 최소 거리 (겹치면 0). q = (x, y, yaw)."""
    kind, (sx, sy, h) = C.CLUTTER[nm]
    T = (q[0], q[1], q[2] if len(q) > 2 else 0.0)
    if kind == 'box':
        return C.poly_gap(body, C.rect_corners(T[:2], T[2], (sx, sy)))
    if kind in ('chair', 'stool', 'bin'):
        if kind == 'bin':
            legs, r = [(0.0, 0.0)], sx / 2
        elif kind == 'stool':
            legs, r = [(0.13 * math.cos(a), 0.13 * math.sin(a)) for a in (0.0, 2.094, 4.189)], 0.015
        else:
            legs, r = [(sx / 2 - 0.02, sy / 2 - 0.02), (-sx / 2 + 0.02, sy / 2 - 0.02), (-sx / 2 + 0.02, -sy / 2 + 0.02), (sx / 2 - 0.02, -sy / 2 + 0.02)], 0.015
        g = 9.0
        for lx, ly in legs:
            w = C.compose(T, (lx, ly, 0.0))[:2]
            d = min(C._seg_dist(w, body[i], body[(i + 1) % 4]) for i in range(4)) - r
            g = min(g, 0.0 if C.in_rect(w, *_body_rect(body)) else d)
        return max(0.0, g)
    g = 9.0                                            # backpack: 부분 상자 3 개 (0.3 rad 돌림)
    for (x, y), (a, b) in (((0, 0), (0.30, 0.20)), ((0.06, 0.13), (0.18, 0.08)), ((-0.03, -0.02), (0.24, 0.16))):
        c_ = C.compose(T, (x, y, 0.0))[:2]
        g = min(g, C.poly_gap(body, C.rect_corners(c_, T[2] + 0.3, (a, b))))
    return g


def _body_rect(body):
    """몸 다각형 (네 꼭짓점) -> (가운데, yaw, 크기) (C.in_rect 인자)."""
    cx, cy = sum(p[0] for p in body) / 4, sum(p[1] for p in body) / 4
    a, b, c = body[0], body[1], body[2]
    return (cx, cy), math.atan2(a[1] - b[1], a[0] - b[0]), (math.hypot(a[0] - b[0], a[1] - b[1]), math.hypot(b[0] - c[0], b[1] - c[1]))


class Sup:
    def __init__(self):
        self.s = Supervisor()
        self.dt = int(self.s.getBasicTimeStep())
        g = self.s.getFromDef
        self.limo, self.holder, self.table = g('LIMO'), g('HOLDER'), g('TABLE')
        self.items = {it: g('ITEM_' + it) for it in C.ORDER}
        self.people = {k: g('PERSON%d' % k) for k in (1, 2)}
        self.clutter = {nm: g('CLUTTER_' + nm) for nm in C.CLUTTER_ORDER}
        self.cpose = {}
        self.link5 = None
        try:
            self.link5 = self.limo.getField('armSlot').getMFNode(0).getFromProtoDef('LINK5')
        except Exception:  # noqa: BLE001
            self.link5 = None
        self.istate = {it: 'holder' for it in C.ORDER}
        self.ihome = {it: list(self.items[it].getField('translation').getSFVec3f()) for it in C.ORDER}
        self.pp = {}                                  # 사람 k -> {path, i, speed, wait, back}
        self.hpose = self._pose(self.holder)
        self.tpose = self._pose(self.table)
        self.clear_min, self.person_min, self.person_wait, self.clutter_min = 9.0, 9.0, 0.0, 9.0
        rclpy.init(args=None)
        self.n = rclpy.create_node('ts_demo_sim_supervisor')
        self.truth_pub = self.n.create_publisher(String, '/ts/sim/truth', 10)
        self.ev_pub = self.n.create_publisher(String, '/ts/sim/event', 10)
        self.n.create_subscription(String, '/ts/sim/cmd', self.on_cmd, 20)
        self.cmds = []
        self.cam = self.s.getDevice('rec_cam')
        self.rec, self.rec_file, self.rec_t = None, None, None
        self.t_pub = 0.0
        self.n.get_logger().info('[sim] 감독 시작 (link5 %s)' % ('있음' if self.link5 else '없음'))

    # ---- 도구
    def _pose(self, node):
        p = node.getPosition()
        return (p[0], p[1], yaw_of_rot(node.getOrientation()))

    def _set(self, node, x, y, z, yaw):
        node.getField('translation').setSFVec3f([float(x), float(y), float(z)])
        node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, float(yaw)])

    def ev(self, **kw):
        self.ev_pub.publish(String(data=json.dumps(kw)))

    def on_cmd(self, m):
        try:
            self.cmds.append(json.loads(m.data))
        except ValueError:
            pass

    # ---- 명령
    def do(self, c):
        op = c.get('op')
        if op == 'layout':
            st = c['start']
            self._set(self.limo, st[0], st[1], C.LIMO_Z, st[2])
            self.limo.resetPhysics()
            h, t = c['holder'], c['table']
            self._set(self.holder, h[0], h[1], 0.0, h[2])
            self._set(self.table, t[0], t[1], 0.0, t[2])
            self.hpose, self.tpose = tuple(h), tuple(t)
            for it in C.ORDER:
                xy = (c.get('items') or {}).get(it)
                if xy is None:
                    xy = (40.0, 40.0)       # 이번에 안 쓰는 물건
                z = C.HOLDER['top_z'] + C.ITEMS[it]['half_h']
                self._set(self.items[it], xy[0], xy[1], z, h[2] + (math.pi / 2 if it in ('spoon', 'chopsticks') else 0.0))
                self.ihome[it] = [xy[0], xy[1], z]
                self.istate[it] = 'holder'
            self.cpose = {}
            for k_, nm in enumerate(C.CLUTTER_ORDER):          # 헷갈리는 물체: 이번 배치에 쓰는 것만 놓고 나머지는 바닥 밖
                node = self.clutter.get(nm)
                if node is None:
                    continue
                q = (c.get('clutter') or {}).get(nm)
                if q is None:
                    self._set(node, -9.0, -9.0 + 0.9 * k_, 0.0, 0.0)
                else:
                    self._set(node, q[0], q[1], 0.0, q[2])
                    self.cpose[nm] = list(q)
            rng_ = random.Random(c.get('id'))              # 다리 색 (실물: 파랑·노랑·빨강·흰색·무늬 종이컵 섞임) 을 에피소드마다
            for fd in ('HOLDER', 'TABLE'):
                for i in range(4):
                    n_ = self.s.getFromDef('%s_LEG%d' % (fd, i))
                    if n_ is not None:
                        n_.getField('baseColor').setSFColor(list(rng_.choice(C.LEG_COLORS)))
            for k in self.people:
                self.pp.pop(k, None)
                self._set(self.people[k], PARK[k][0], PARK[k][1], PED_Z, 0.0)
            self.clear_min, self.person_min, self.person_wait, self.clutter_min = 9.0, 9.0, 0.0, 9.0
            self.clutter_min_at = None
            self.layout_id = c.get('id')
            self._done_at = self.s.getTime() + 0.5      # 물리 초기화가 끝나고 알림
        elif op == 'item':
            it = c['name']
            node = self.items.get(it)
            if node is None:
                return
            if c['do'] == 'attach':
                self.istate[it] = 'gripper'
            elif c['do'] == 'place':
                self.istate[it] = 'table'
                z = float(c.get('z', C.TABLE['top_z'])) + C.ITEMS[it]['half_h']
                self._set(node, c['xy'][0], c['xy'][1], z, float(c.get('yaw', 0.0)))
            elif c['do'] == 'back':
                self.istate[it] = 'holder'
                hx, hy, hz = self.ihome[it]
                self._set(node, hx, hy, hz, self.hpose[2])
        elif op == 'view':
            # 화면 시점 옮기기 (사진용): {"op": "view", "eye": [x,y,z], "target": [x,y,z]} 또는 {"op": "view", "reset": true}
            from gen_demo_world import look_at
            vp = self.s.getFromDef('VIEW')
            if vp is not None:
                eye, tgt = (c.get('eye'), c.get('target')) if not c.get('reset') else ((0.6, -4.6, 6.6), (0.8, 0.2, 0.0))
                vp.getField('position').setSFVec3f([float(v) for v in eye])
                vp.getField('orientation').setSFRotation(list(look_at(tuple(eye), tuple(tgt))))
            me = self.s.getSelf()              # 녹화 카메라 (감독 로봇) 도 같은 시점
            me.getField('translation').setSFVec3f([float(v) for v in eye])
            me.getField('rotation').setSFRotation(list(look_at(tuple(eye), tuple(tgt))))
        elif op == 'movie_start':
            # 녹화 = 감독 로봇의 카메라 (rec_cam, 1280x720) 를 시뮬 25 fps 로 찍어 ffmpeg 로 h264. Webots 자체 녹화 (movieStartRecording) 는
            # 11/22 에 멈춘 직후 세 번 Webots 를 죽여서 (17:13·17:29 Segmentation fault, 18:24 그냥 꺼짐) 버림. 카메라는 화면 밖에서 그려 다른 창과 무관
            if self.rec is not None or self.cam is None:
                self.ev(ev='movie_busy', file=c['file'])
            else:
                W, H = self.cam.getWidth(), self.cam.getHeight()
                self.cam.enable(40)
                self.rec = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgra', '-s', '%dx%d' % (W, H),
                                             '-r', '25', '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '22', '-pix_fmt', 'yuv420p',
                                             c['file']], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.rec_file, self.rec_t = c['file'], None
        elif op == 'shot':
            # 사진 = 같은 카메라 한 장 (PNG). Webots exportImage 는 쓰지 않음
            if self.cam is not None:
                self.cam.enable(40)
                self.s.step(self.dt * 5)
                self.cam.saveImage(c['file'], 90)
                if self.rec is None:
                    self.cam.disable()
        elif op == 'movie_stop':
            if self.rec is not None:
                p_, f_ = self.rec, self.rec_file
                self.rec = None
                self.cam.disable()
                p_.stdin.close()
                import threading
                threading.Thread(target=lambda: (p_.wait(), self.ev(ev='movie_ready', file=f_, failed=p_.returncode != 0)), daemon=True).start()
        elif op == 'person':
            k = int(c.get('k', 1))
            path = [tuple(map(float, p)) for p in c['path']]
            if k in self.pp and self.pp[k].get('pos') is not None:
                path = [tuple(self.pp[k]['pos'])] + path        # 걷던 중·서 있던 사람: 지금 자리에서 이어서
            if len(path) >= 2 and k in self.people:
                self.pp[k] = {'path': path, 'i': 0, 'pos': path[0], 'speed': float(c.get('speed', 0.6)), 'wait': 0.0, 'back': False,
                              'phase': 0.0, 'waited': False, 'hold': bool(c.get('hold')), 'id': c.get('id')}

    # ---- 매 걸음
    def limo_poly(self, pose):
        return C.rect_corners(pose[:2], pose[2], C.BODY)

    def step_people(self, dt, lp):
        body = self.limo_poly(lp)
        for k, st in list(self.pp.items()):
            path = st['path']
            if st['i'] >= len(path) - 1:
                if st.get('hold'):             # 막아서기: 끝 점에 서 있음 (다음 명령까지)
                    if not st.get('arrived'):
                        st['arrived'] = True
                        self.ev(ev='person_arrived', k=k, id=st.get('id'))
                    continue
                self._set(self.people[k], PARK[k][0], PARK[k][1], PED_Z, 0.0)
                self.pp.pop(k)
                self.ev(ev='person_done', k=k, waited=st['waited'], id=st.get('id'))
                continue
            a, b = st['pos'], path[st['i'] + 1]
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            step = min(d, st['speed'] * dt)
            nxt = (a[0] + step * math.cos(h), a[1] + step * math.sin(h))
            # 예의: 다음 자리가 LIMO 몸 0.45 m 안이면 멈춤 (앞쪽일 때만)
            gap = min(C.poly_gap(body, C.rect_corners(nxt, h, (0.2, 0.4))), 9.0)
            ahead = math.cos(math.atan2(lp[1] - a[1], lp[0] - a[0]) - h) > 0.0
            if gap < 0.45 and ahead:
                st['wait'] += dt
                self.person_wait += dt
                if not st['waited']:
                    st['waited'] = True
                    self.ev(ev='person_wait', k=k)
                if st['wait'] > 6.0 and not st['back']:      # 오래 막히면 왔던 길로 돌아감
                    st['back'] = True
                    st['path'] = [st['pos']] + list(reversed(path[:st['i'] + 1]))
                    st['i'], st['wait'] = 0, 0.0
                continue
            st['wait'] = 0.0
            st['pos'] = nxt
            if step >= d - 1e-6:
                st['i'] += 1
            st['phase'] += step
            node = self.people[k]
            self._set(node, nxt[0], nxt[1], PED_Z, h)
            self.gait(node, st['phase'])

    def gait(self, node, phase):
        """걷는 모습 (다리·팔 흔들기, 걸음 길이 1.1 m 한 주기). 라이다에도 다리 두 점이 앞뒤로 움직이는 사람으로 보인다."""
        if not hasattr(self, '_gait_f'):
            self._gait_f = {}
        f = self._gait_f.get(id(node))
        if f is None:
            try:
                f = {n: node.getField(n) for n in GAIT}
            except Exception:  # noqa: BLE001
                f = {}
            self._gait_f[id(node)] = f
        if not f or any(v is None for v in f.values()):
            return
        a = math.sin(phase * 2 * math.pi / 1.1)
        f['leftLegAngle'].setSFFloat(-0.45 * a)
        f['rightLegAngle'].setSFFloat(0.45 * a)
        f['leftLowerLegAngle'].setSFFloat(0.5 * max(0.0, a))
        f['rightLowerLegAngle'].setSFFloat(0.5 * max(0.0, -a))
        f['leftArmAngle'].setSFFloat(0.35 * a)
        f['rightArmAngle'].setSFFloat(-0.35 * a)

    def legs_of(self, k):
        st = self.pp.get(k)
        if st is None:
            return []
        p = self.people[k].getPosition()
        yaw = yaw_of_rot(self.people[k].getOrientation())
        return [C.compose((p[0], p[1], yaw), (0.0, 0.1, 0.0))[:2], C.compose((p[0], p[1], yaw), (0.0, -0.1, 0.0))[:2]]

    def run(self):
        t_prev = self.s.getTime()
        self._done_at = None
        while self.s.step(self.dt) != -1:
            rclpy.spin_once(self.n, timeout_sec=0)
            while self.cmds:
                try:
                    self.do(self.cmds.pop(0))
                except Exception as e:  # noqa: BLE001
                    self.n.get_logger().error('[sim] 명령 오류: %s' % e)
            t = self.s.getTime()
            dt, t_prev = t - t_prev, t
            if self.rec is not None and (self.rec_t is None or t - self.rec_t >= 0.04 - 1e-6):
                self.rec_t = t if self.rec_t is None else self.rec_t + 0.04
                img = self.cam.getImage()
                if img:
                    try:
                        self.rec.stdin.write(img)
                    except (BrokenPipeError, OSError):
                        self.rec = None
            if self._done_at is not None and t >= self._done_at:
                self._done_at = None
                self.ev(ev='layout_done', id=self.layout_id)
            lp = self._pose(self.limo)
            self.step_people(dt, lp)
            # 붙인 물건은 손끝을 따라감
            if self.link5 is not None:
                p, R = self.link5.getPosition(), self.link5.getOrientation()
                tp = [p[i] + R[3 * i] * TOOL[0] + R[3 * i + 1] * TOOL[1] + R[3 * i + 2] * TOOL[2] for i in range(3)]
            else:
                tp = [lp[0], lp[1], 0.45]
            for it, s_ in self.istate.items():
                if s_ == 'gripper':
                    self._set(self.items[it], tp[0], tp[1], tp[2] - 0.03, lp[2])
            body = self.limo_poly(lp)
            for c, (x, y, yw) in ((C.HOLDER, self.hpose), (C.TABLE, self.tpose)):
                self.clear_min = min(self.clear_min, C.poly_gap(body, C.rect_corners((x, y), yw, c['top'])))
            for nm, q in self.cpose.items():               # 헷갈리는 물체 (상자·통·의자 다리 등) 도 가구: 닿으면 실패 (11/23 리드 검은 상자에 붙어 6 분)
                g_ = clutter_gap(nm, q, body)
                if g_ < self.clutter_min:                   # 11/24: 어느 물체에 언제·어디서 가장 가까웠나 (닿음 원인 확인용)
                    self.clutter_min_at = {'name': nm, 't': round(t, 1), 'limo': [round(v, 3) for v in lp]}
                self.clutter_min = min(self.clutter_min, g_)
            pts = []
            pgap = {}
            for k in self.people:
                for q in self.legs_of(k):
                    pts.append(q)
                    g = min(C._seg_dist(q, body[i], body[(i + 1) % 4]) for i in range(4)) - LEG_R
                    if C.in_rect(q, lp[:2], lp[2], C.BODY):
                        g = 0.0
                    self.person_min = min(self.person_min, g)
                    pgap[k] = min(pgap.get(k, 9.0), g)
            if t - self.t_pub >= 0.1:
                self.t_pub = t
                d = {'t': round(t, 2), 'limo': [round(v, 4) for v in lp], 'holder': list(self.hpose), 'table': list(self.tpose),
                     'items': {it: {'xyz': [round(v, 4) for v in self.items[it].getPosition()], 'state': self.istate[it]} for it in C.ORDER},
                     'people': [list(self.pp[k]['pos']) if k in self.pp else None for k in (1, 2)],
                     'clutter': self.cpose,
                     'people_gap': [round(pgap.get(k, 9.0), 4) for k in (1, 2)],      # 사람 k 다리 - LIMO 몸 지금 간격 (m, 0 이하 = 닿음)
                     'people_arrived': [bool(self.pp[k].get('arrived')) if k in self.pp else False for k in (1, 2)],
                     'clear_min': round(self.clear_min, 4), 'clutter_min': round(self.clutter_min, 4), 'clutter_min_at': getattr(self, 'clutter_min_at', None), 'person_min': round(self.person_min, 4), 'person_wait_s': round(self.person_wait, 1)}
                self.truth_pub.publish(String(data=json.dumps(d)))


if __name__ == '__main__':
    Sup().run()
