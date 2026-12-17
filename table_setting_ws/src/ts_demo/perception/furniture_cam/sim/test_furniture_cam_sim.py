#!/usr/bin/env python3
"""[시뮬 시험 전용] 시험 월드의 LIMO 를 제자리에서 한 바퀴 돌리고(+ 앞으로 0.4 m 가서 다시 한 바퀴) furniture_cam 출력을
정답(월드 .json)과 비교한다. odom 은 원점에서 시작하므로 odom 좌표 = 월드 좌표. 실물에는 쓰지 않는다 (시뮬 열린 고리 주행).

사용: ROS_DOMAIN_ID=78 python3 test_furniture_cam_sim.py --layout 0 [--out ~/ts_furniture_data/simtest/l0]
"""
import argparse
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

D = os.path.dirname(os.path.abspath(__file__))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def inside(o, p, margin):
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    dx, dy = p[0] - o['x'], p[1] - o['y']
    return abs(c * dx + s * dy) <= o['L'] / 2 + margin and abs(-s * dx + c * dy) <= o['W'] / 2 + margin


class Tester(Node):
    def __init__(self, out):
        super().__init__('furniture_cam_tester')
        self.out = out
        self.pose = None
        self.dets = []
        self.last_img = 0.0
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/ts/furniture/camera_detections', self.on_det, 10)
        self.create_subscription(Image, '/ts/furniture/camera_debug', self.on_img, 2)
        self.pub = self.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_det(self, m):
        self.dets.append((self.pose, json.loads(m.data)))

    def on_img(self, m):
        now = time.time()
        if now - self.last_img < 2.0:
            return
        self.last_img = now
        import cv2
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        cv2.imwrite(os.path.join(self.out, f'dbg_{len(os.listdir(self.out)):03d}.jpg'), a)

    def cmd(self, v, w):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.twist.linear.x, t.twist.angular.z = v, w
        self.pub.publish(t)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def turn(self, total, w=0.3):
        acc, last = 0.0, self.pose[2]
        while abs(acc) < total:
            self.cmd(0.0, w)
            self.spin_for(0.05)
            y = self.pose[2]
            acc += math.atan2(math.sin(y - last), math.cos(y - last))
            last = y
        self.cmd(0.0, 0.0)

    def forward(self, dist, v=0.1):
        x0, y0, _ = self.pose
        while math.hypot(self.pose[0] - x0, self.pose[1] - y0) < dist:
            self.cmd(v, 0.0)
            self.spin_for(0.05)
        self.cmd(0.0, 0.0)


def evaluate(dets, gt):
    stats = {o['name']: dict(cls=o['cls'], frames=0, decided={}, center_err=[], sides=[]) for o in gt}
    fp = 0
    n_msgs = len(dets)
    for pose, msg in dets:
        for d in msg['detections']:
            c = d.get('center_target')
            pts = [c] if c else []
            pts += [f['p0'] for f in d.get('faces_target', [])] + [f['p1'] for f in d.get('faces_target', [])]
            if not pts:
                continue
            best, bn = None, 0
            for o in gt:
                n = sum(inside(o, p, 0.1) for p in pts)
                if n > bn:
                    best, bn = o, n
            if best is None:
                if d['cls'] in ('holder', 'table'):
                    fp += 1
                continue
            s = stats[best['name']]
            s['frames'] += 1
            s['decided'][d['cls']] = s['decided'].get(d['cls'], 0) + 1
            if d['cls'] in ('holder', 'table') and c and d.get('center_quality') in ('both', 'one_side'):
                s['center_err'].append(math.hypot(c[0] - best['x'], c[1] - best['y']))
            for ln, bd in ((d['size']['a'], d['size']['a_bounded']), (d['size']['b'], d['size']['b_bounded'])):
                if ln is not None and bd:
                    s['sides'].append(ln)
    print(f'messages {n_msgs}, holder/table claims not on any object: {fp}')
    for name, s in stats.items():
        ce = np.median(s['center_err']) * 100 if s['center_err'] else float('nan')
        sides = np.round(np.percentile(s['sides'], [10, 50, 90]), 3).tolist() if s['sides'] else []
        print(f"{name:7s} ({s['cls']:10s}) seen in {s['frames']:4d} dets  classes {s['decided']}  center err median {ce:.1f} cm (n={len(s['center_err'])}, both/one_side)  "
              f"bounded side p10/50/90 {sides}")
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', type=int, default=0)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    out = os.path.expanduser(a.out or f'~/ts_furniture_data/simtest/l{a.layout}')
    os.makedirs(out, exist_ok=True)
    gt = json.load(open(os.path.join(D, 'worlds', f'furniture_cam_test_{a.layout}.json')))
    rclpy.init()
    n = Tester(out)
    t0 = time.time()
    while (n.pose is None or not n.dets) and time.time() - t0 < 120:
        n.spin_for(0.5)
    if n.pose is None or not n.dets:
        print('no odom or no detections (is furniture_cam running?)')
        return
    n.dets.clear()
    n.turn(2 * math.pi + 0.3)
    n.forward(0.4)
    n.turn(2 * math.pi + 0.3, w=-0.3)
    n.spin_for(1.0)
    with open(os.path.join(out, 'detections.jsonl'), 'w') as f:
        for pose, msg in n.dets:
            f.write(json.dumps(dict(pose=pose, msg=msg)) + '\n')
    stats = evaluate(n.dets, gt)
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(stats, f, indent=1)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
