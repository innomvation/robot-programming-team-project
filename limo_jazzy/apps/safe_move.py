#!/usr/bin/env python3
"""LIMO 안전 이동 (닫힌 고리): turn <deg> | drive <m> [speed]
- 회전·거리: /odometry/filtered (IMU+바퀴 EKF)
- 장애물 정지(drive 만): 라이다 진행 방향 ±35°, self_r(기본 0.24 m, 팔이 쥔 물체) 보다 멀고 stop_r(0.35 m) 보다 가까운 점 3개 이상,
  또는 본체 깊이 카메라 가운데 영역에서 0.30~0.40 m 화소가 3% 넘으면 정지. 후진은 라이다 뒤를 못 보므로 0.2 m 이하만 허용.
- 자세 피드백이 0.5 s 넘게 끊기면(EKF·바퀴 노드가 죽음) 멈추고 실패로 끝낸다. SIGTERM·Ctrl+C 에도 바퀴 0 을 보내고 끝낸다.
- 끝나면 결과 한 줄(JSON) 출력.
- Jazzy: limo_jazzy 의 ts_apps 컨테이너 안에서 `limo_jazzy.sh move turn 30` 처럼 부른다 (도메인·발견 범위는 스크립트가 넣음).
  예전 위치: LIMO 호스트 ~/ts_sense/safe_move.py (Humble, ROS_LOCALHOST_ONLY=1)."""
import json, math, signal, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Image

SELF_R = float(sys.argv[4]) if len(sys.argv) > 4 else 0.24
STOP_R = 0.35
ODOM_STALE_S = 0.5


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class M(Node):
    def __init__(self):
        super().__init__('ts_safe_move')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.odom_t = 0.0
        self.block = None
        self.depth_block = False
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.odom_t = time.monotonic()

    def odom_stale(self):
        return time.monotonic() - self.odom_t > ODOM_STALE_S

    def on_scan(self, s):
        n = 0
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment
            if not (SELF_R < r < 1.0):
                continue
            x, y = r * math.cos(a), r * math.sin(a)          # 라이다 기준 (라이다는 몸 중심 앞 0.103 m)
            # 리모가 지나갈 폭(반폭 0.11 + 여유 0.03) 안, 라이다 앞 0.05~0.30 m (몸 앞끝 약 0.06 m 앞부터) 만 장애물
            if abs(y) < 0.14 and 0.05 < x < 0.30:
                n += 1
        self.block = n

    def on_depth(self, m):
        if m.encoding not in ('16UC1', 'mono16'):
            return
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
        h, w = d.shape
        roi = d[h // 3: 2 * h // 3, w // 4: 3 * w // 4]
        near = ((roi > 300) & (roi < 400)).mean()
        self.depth_block = bool(near > 0.03); self.depth_near = float(near)

    def stop(self):
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)


def spin_until(n, cond, t):
    t0 = time.time()
    while time.time() - t0 < t and not cond():
        rclpy.spin_once(n, timeout_sec=0.05)


def main():
    # rclpy 기본 신호 처리는 Ctrl+C 때 컨텍스트를 먼저 꺼서 finally 의 바퀴 0 발행이 실패한다 -> 끄고 파이썬 KeyboardInterrupt 로 받는다
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = M()
    spin_until(n, lambda: n.odom is not None and n.block is not None, 5)
    if n.odom is None:
        print(json.dumps({'ok': False, 'why': 'odom 없음'}, ensure_ascii=False)); return
    cmd, val = sys.argv[1], float(sys.argv[2])
    spd = float(sys.argv[3]) if len(sys.argv) > 3 else 0.06
    x0, y0, th0 = n.odom
    res = {'ok': True}
    t_end = time.time() + 40
    reached = False
    try:
        if cmd == 'turn':
            tgt = th0 + math.radians(val)
            while time.time() < t_end:
                rclpy.spin_once(n, timeout_sec=0.05)
                if n.odom_stale():
                    res = {'ok': False, 'why': '자세(odom) 끊김'}
                    break
                e = math.atan2(math.sin(tgt - n.odom[2]), math.cos(tgt - n.odom[2]))
                if abs(e) < math.radians(1.5):
                    reached = True
                    break
                w = max(0.12, min(0.35, 1.2 * abs(e))) * (1 if e > 0 else -1)
                tw = Twist(); tw.angular.z = w; n.pub.publish(tw)
            res['turned_deg'] = round(math.degrees(math.atan2(math.sin(n.odom[2] - th0), math.cos(n.odom[2] - th0))), 1)
        elif cmd == 'drive':
            if val < 0 and val < -0.2:
                print(json.dumps({'ok': False, 'why': '후진은 0.2 m 이하만'}, ensure_ascii=False)); return
            sgn = 1 if val > 0 else -1
            while time.time() < t_end:
                rclpy.spin_once(n, timeout_sec=0.05)
                if n.odom_stale():
                    res = {'ok': False, 'why': '자세(odom) 끊김'}
                    break
                dx = math.hypot(n.odom[0] - x0, n.odom[1] - y0)
                if dx >= abs(val) - 0.005:
                    reached = True
                    break
                if sgn > 0 and ((n.block or 0) >= 3 or n.depth_block):
                    res = {'ok': False, 'why': '앞 장애물', 'lidar_pts': n.block, 'depth': n.depth_block, 'depth_near': round(getattr(n,'depth_near',0),3)}
                    break
                tw = Twist(); tw.linear.x = sgn * min(spd, max(0.03, 0.8 * (abs(val) - dx))); n.pub.publish(tw)
            res['moved_m'] = round(math.hypot(n.odom[0] - x0, n.odom[1] - y0), 3)
            res['yaw_drift_deg'] = round(math.degrees(n.odom[2] - th0), 1)
    except KeyboardInterrupt:
        res = {'ok': False, 'why': '중단 (Ctrl+C/SIGTERM)'}
    finally:
        n.stop()
        n.destroy_node()
        rclpy.try_shutdown()
    if res.get('ok') and not reached:
        # 40 s 안에 목표에 못 닿았으면 성공이 아니다 (바퀴가 헛돌거나 odom 이 안 움직인 경우)
        res['ok'] = False
        res['why'] = '시간 초과 (목표 못 닿음)'
    print(json.dumps(res, ensure_ascii=False))


main()
