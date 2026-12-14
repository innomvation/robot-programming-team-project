#!/usr/bin/env python3
"""[시뮬 전용 · 실물에 배포 금지] Webots LIMO 가 실물 LIMO 처럼 움직이게 바퀴 명령을 바꾸는 노드 (11/27 리드).

실물 LIMO 는 느린 곡선을 명령대로 못 돈다 (11/26 20:32 bag: v 0.05·w 0.27 명령에 실제 v 0.087·w 0.066).
제자리 회전과 곧게 가기는 명령을 잘 따른다. Webots LIMO 는 명령을 거의 그대로 따라가서, 시뮬에서는 곡선 보정이 잘 되는 것처럼 보였다.
그래서 시뮬에서만 실물 bag 으로 맞춘 응답 (config/limo_motion_fit_1126.json, fit_motion.py) 을 바퀴 명령에 씌운다.

  /cmd_vel (ts_nav_bridge 가 내는 실물과 같은 바퀴 명령) -> [이 노드] -> /ts/sim/cmd_vel_shaped -> sim_robot_io (remap) -> Webots

모형 (명령 선속도 크기 |v| 로 구간):
  Kw(|v|): |v| < 0.01 제자리 회전 값, 0.01~0.02 에서 느린 곡선 값으로, 0.02~0.08 느린 곡선 값, 0.08~0.20 빠름 값으로 직선 보간 (bag 에 이 구간
           표본이 없음 = 보간), 0.20 넘으면 빠름 값
  Kv: 거의 곧게 (|w| <= 0.05) 면 곧게 값, 돌면서면 돌면서 값 (|w| 0.05~0.15 사이는 섞음). 값이 없는 구간은 1
  그다음 1차 지연 tau (맞춘 값). 명령이 0.5 s 넘게 안 오면 0 한 번 내고 멈춤.
SIM_SHAPE=0 이면 그대로 통과 (비교용).
"""
import limo_track_1211 as L
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist

HERE = os.path.dirname(os.path.abspath(__file__))
FIT = os.environ.get('SIM_MOTION_FIT') or os.path.join(HERE, '..', 'config', 'limo_motion_fit_1126.json')


def lerp(a, b, t):
    return a + (b - a) * max(0.0, min(1.0, t))


class Model:
    def __init__(self, path):
        d = json.load(open(path))
        self.tau = float(d.get('tau_s') or 0.0)
        B = d['bins']
        g = lambda i, k, dflt=1.0: (B[i].get(k) if B[i].get(k) is not None else dflt)
        self.kw0, self.kw1, self.kw3 = g(0, 'Kw'), g(1, 'Kw'), g(3, 'Kw')
        self.kvs1, self.kvc1 = g(1, 'Kv_straight'), g(1, 'Kv_turning')
        self.kvs3, self.kvc3 = g(3, 'Kv_straight'), g(3, 'Kv_turning')
        self.src = d.get('source', path)

    def kw(self, av):
        if av < 0.01:
            return self.kw0
        if av < 0.02:
            return lerp(self.kw0, self.kw1, (av - 0.01) / 0.01)
        if av < 0.08:
            return self.kw1
        if av < 0.20:
            return lerp(self.kw1, self.kw3, (av - 0.08) / 0.12)
        return self.kw3

    def kv(self, av, aw):
        if av < 0.02:
            return 1.0
        mix = max(0.0, min(1.0, (aw - 0.05) / 0.10))
        if av < 0.08:
            s, c = self.kvs1, self.kvc1
        elif av < 0.20:
            t = (av - 0.08) / 0.12
            s, c = lerp(self.kvs1, self.kvs3, t), lerp(self.kvc1, self.kvc3, t)
        else:
            s, c = self.kvs3, self.kvc3
        return lerp(s, c, mix)

    def describe(self):
        return ('실물 맞춤 (%s): 1차 지연 %.2f s | Kw 제자리 %.2f · 느린 곡선(|v| 0.02~0.08) %.2f · 빠름(|v|>=0.2) %.2f | '
                'Kv 느린 곧게 %.2f · 느린 돌면서 %.2f · 빠름 %.2f/%.2f' % (
                    self.src, self.tau, self.kw0, self.kw1, self.kw3, self.kvs1, self.kvc1, self.kvs3, self.kvc3))


def main():
    rclpy.init(args=sys.argv)
    n = rclpy.create_node('ts_sim_cmd_vel_shaper')
    on = os.environ.get('SIM_SHAPE', '1') != '0'
    M = Model(FIT)
    n.get_logger().info(('[시뮬 전용] 바퀴 명령 바꿈 켬 - ' + M.describe()) if on else '[시뮬 전용] SIM_SHAPE=0: 그대로 통과')
    pub = n.create_publisher(Twist, '/ts/sim/cmd_vel_shaped', 10)
    st = {'cmd': None, 't': 0.0, 'v': 0.0, 'w': 0.0, 'sent_zero': True, 'tlog': 0.0}

    def on_cmd(m):
        st['cmd'], st['t'] = m, time.monotonic()
        if not on:
            pub.publish(m)

    n.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    dt = 0.02

    def tick():
        if not on or st['cmd'] is None:
            return
        now = time.monotonic()
        if now - st['t'] > 0.5:
            st['v'] = st['w'] = 0.0
            if not st['sent_zero']:
                pub.publish(Twist())
                st['sent_zero'] = True
            return
        c = st['cmd']
        av, aw = abs(c.linear.x), abs(c.angular.z)
        tv, tw = L.kv(c.linear.x) * c.linear.x, L.kw(c.linear.x, c.angular.z) * c.angular.z    # 12/11 실물 측정 표
        a = 1.0 if M.tau <= 0 else dt / (M.tau + dt)
        st['v'] += a * (tv - st['v'])
        st['w'] += a * (tw - st['w'])
        out = Twist()
        out.linear.x, out.angular.z = st['v'], st['w']
        pub.publish(out)
        st['sent_zero'] = False
        if now - st['tlog'] > 2.0 and (av > 1e-3 or aw > 1e-3):
            n.get_logger().info('명령 v %+.3f w %+.3f -> 바꾼 값 v %+.3f w %+.3f' % (c.linear.x, c.angular.z, tv, tw))
            st['tlog'] = now

    n.create_timer(dt, tick)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
