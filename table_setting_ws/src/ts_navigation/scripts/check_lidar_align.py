#!/usr/bin/env python3
"""Webots 에서 라이다 평행 주차 시험 (check_lidar_align.sh 가 시뮬을 띄운 뒤 부른다).

worlds/limo_lidar_align.wbt 의 슈퍼바이저 align_probe 로 LIMO 를 가르친 자리 + 흐트러짐(앞, 왼쪽, 회전°) 에 옮기고
`lidar_align.py --profile sim align <자리>` 를 돌린 뒤, 참 위치(슈퍼바이저)로 가르친 자리와의 최종 오차를 잰다.

  python3 check_lidar_align.py --stations ST.yaml --out OUT.md \
      --station holder_a@0,0,0 --trials="0.05,0,0 -0.05,0,0 0,0.03,0 ..." \
      [--station table1_seat1@1.25,0,0 --trials="..."]   (-로 시작하는 값이라 = 로 붙인다)
자리마다: 가르친 자리(월드 x, y, 회전°)로 옮겨 teach -> 흐트러진 출발점마다 align. 결과 표(마크다운)를 --out 에 쓴다.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))


class Probe:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('check_lidar_align')
        self.pub = self.node.create_publisher(String, '/sim_probe/set', 10)
        self.pose = None
        self.node.create_subscription(String, '/sim_probe/pose', self._cb, 10)

    def _cb(self, m):
        self.pose = json.loads(m.data)

    def spin(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def get(self):
        self.pose = None
        while self.pose is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.pose

    def rtf(self, sec=2.0):
        """시뮬 속도 = 시뮬 시간 / 벽시계 시간 (align 은 벽시계로 제어하므로 1 에 가까워야 한다)."""
        a, t0 = self.get()['t'], time.time()
        self.spin(sec)
        return (self.get()['t'] - a) / (time.time() - t0)

    def wait_rtf(self, need, max_wait=120.0):
        t0 = time.time()
        r = self.rtf()
        while r < need and time.time() - t0 < max_wait:
            print('  시뮬 속도 %.2f 배 < %.2f -> 기다림' % (r, need), flush=True)
            r = self.rtf()
        return r

    def set(self, x, y, yaw_deg):
        for _ in range(3):
            self.pub.publish(String(data='%.5f %.5f %.4f' % (x, y, yaw_deg)))
            self.spin(0.1)
        self.spin(2.0)     # 내려앉고 멈출 때까지


def rel(p, ref):
    """p 를 ref(가르친 자리) 기준 (앞, 왼쪽, 회전°) 으로."""
    h = math.radians(ref['yaw_deg'])
    dx, dy = p['x'] - ref['x'], p['y'] - ref['y']
    return (math.cos(h) * dx + math.sin(h) * dy, -math.sin(h) * dx + math.cos(h) * dy,
            (p['yaw_deg'] - ref['yaw_deg'] + 180) % 360 - 180)


def run(cmd, log):
    with open(log, 'a') as f:
        f.write('\n$ %s\n' % ' '.join(cmd))
        f.flush()
        t0 = time.time()
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        f.write(r.stdout)
    return r.returncode, r.stdout, time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stations', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--log', default=None)
    ap.add_argument('--station', action='append', required=True, help='이름@x,y,yaw_deg (월드)')
    ap.add_argument('--trials', action='append', required=True, help='"앞,왼쪽,회전° ..." (m, m, °) 자리마다 하나')
    ap.add_argument('--min-rtf', type=float, default=0.85, help='시뮬 속도가 이보다 느리면 시도 전에 기다림')
    a = ap.parse_args()
    log = a.log or os.path.splitext(a.out)[0] + '.log'
    base = [sys.executable, os.path.join(HERE, 'lidar_align.py'), '--profile', 'sim', '--stations', a.stations]
    pr = Probe()
    pr.get()
    rows = []
    for spec, trials in zip(a.station, a.trials):
        name, xyz = spec.split('@')
        tx, ty, tyaw = (float(v) for v in xyz.split(','))
        pr.set(tx, ty, tyaw)
        ref = pr.get()
        pr.wait_rtf(a.min_rtf)
        rc, out, _ = run(base + ['teach', name], log)
        print(out.strip(), flush=True)
        if rc != 0:
            rows.append((name, 'teach', 'FAIL', out.strip().splitlines()[-1], '', '', '', '', '', ''))
            continue
        for k, tr in enumerate(trials.split(), 1):
            f, l, d = (float(v) for v in tr.split(','))
            h = math.radians(ref['yaw_deg'])
            pr.set(ref['x'] + math.cos(h) * f - math.sin(h) * l, ref['y'] + math.sin(h) * f + math.cos(h) * l,
                   ref['yaw_deg'] + d)
            s0 = rel(pr.get(), ref)
            rtf = pr.wait_rtf(a.min_rtf)
            rc, out, dt = run(base + ['align', name], log)
            pr.spin(1.0)
            e = rel(pr.get(), ref)
            last = [ln for ln in out.splitlines() if ln.startswith(('성공', '실패', '취소'))]
            msg = last[-1] if last else out.strip().splitlines()[-1]
            ok = rc == 0
            row = (name, '%+.1f, %+.1f, %+.0f°' % (f * 100, l * 100, d),
                   '%+.1f, %+.1f, %+.1f°' % (s0[0] * 100, s0[1] * 100, s0[2]),
                   'PASS' if ok else 'FAIL', '%+.1f' % (e[0] * 100), '%+.1f' % (e[1] * 100), '%+.2f' % e[2],
                   '%.0f' % dt, '%.2f' % rtf, msg.split(' | ')[0])
            rows.append(row)
            print(' | '.join(row), flush=True)
    hdr = ('자리', '흐트러짐 (앞 cm, 왼쪽 cm, 회전)', '실제 출발 (참값)', '결과', '최종 앞뒤 cm', '최종 좌우 cm',
           '최종 회전 °', '걸린 시간 s', '시뮬 속도', 'align 출력')
    with open(a.out, 'w') as f:
        f.write('| ' + ' | '.join(hdr) + ' |\n|' + '---|' * len(hdr) + '\n')
        for r in rows:
            f.write('| ' + ' | '.join(r) + ' |\n')
        tr = [r for r in rows if r[1] != 'teach']
        okr = [r for r in tr if r[3] == 'PASS']
        within = [r for r in tr if abs(float(r[4])) <= 1.0 and abs(float(r[5])) <= 1.0 and abs(float(r[6])) <= 1.0]
        f.write('\nalign 성공 %d/%d, 참값으로 1 cm·1° 안 %d/%d\n' % (len(okr), len(tr), len(within), len(tr)))
    print(open(a.out).read())
    pr.node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
