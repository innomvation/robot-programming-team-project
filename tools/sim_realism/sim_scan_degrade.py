#!/usr/bin/env python3
"""[시뮬 전용] /scan_raw (Webots 라이다, 깨끗함) -> /scan (실물처럼 나쁘게). header·각도·빔 수 그대로.
 1) 튀는 점: 장마다 확률 SPIKE_P(0.1) 로 1~2 빔을 0.15~0.6 m 가짜 거리로 바꿈
 2) 검은 면(식기함) 빠짐: 가구 참값(/ts/sim/truth) 으로 어느 가구에 맞았나 판정, demo_runner.yaml geom.table.refl
    (k, lo, hi): cos(입사각) > clip(k·거리, lo, hi) 일 때만 보임. 식탁(흰 면)은 약하게 (k·0.3, lo·0.5, hi·0.6)
 3) 비스듬한 면 빠짐: 입사각 > GRAZE_DEG(75°) 이면 확률 GRAZE_P(0.8) 로 뺌 (가구 사각형 참값으로 계산)
빠진 빔 = 0.0 (실물 드라이버처럼 invalid=0, intensity 0).
환경변수: SIM_SCAN_DEGRADE=0 이면 그대로 전달. SPIKE_P, GRAZE_DEG, GRAZE_P, SIM_SCAN_SEED. 켜는 법: bring.sh 가 자동 (SIM_SCAN_DEGRADE != 0)."""
import json, math, os, random
import numpy as np, yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

ON = os.environ.get('SIM_SCAN_DEGRADE', '1') != '0'
SPIKE_P = float(os.environ.get('SPIKE_P', 0.1))
GRAZE_DEG = float(os.environ.get('GRAZE_DEG', 75.0))
GRAZE_P = float(os.environ.get('GRAZE_P', 0.8))
LIDAR_X = 0.103
DELAY = [float(x) for x in os.environ.get('SIM_SCAN_DELAY', '0.08,0.15').split(',')]   # 12/12 실물: /scan 이 stamp 보다 0.08~0.15 s 늦게 옴 (0 이면 끔)
SIZE = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}
HERE = os.path.dirname(os.path.abspath(__file__))
try:
    G = yaml.safe_load(open(os.path.join(HERE, 'src/table_setting_ws/src/ts_demo/config/demo_runner.yaml')))['geom']['table']
    K, LO, HI, _ = G.get('refl', (0.45, 0.2, 0.85, 0.1))
except Exception:
    K, LO, HI = 0.45, 0.2, 0.85
RS = float(os.environ.get('SIM_REFL_SCALE', 1.0))   # 검은 면 반사 문턱 배율 (1 = demo_runner.yaml 값 그대로, 작을수록 잘 보임)
K, LO = K * RS, LO * RS
REFL = {'holder': (K, LO, HI), 'table': (K * 0.3, LO * 0.5, HI * 0.6)}   # 식탁(흰 면)은 약하게
rng = random.Random(int(os.environ.get('SIM_SCAN_SEED', 12)))


def hit_box(o, d, c, yaw, half):
    """광선 o + t d 가 가구 사각형(중심 c, 방향 yaw, 반쪽 크기 half) 에 처음 닿는 거리 t 와 cos(입사각). 안 닿으면 None."""
    cs, sn = math.cos(yaw), math.sin(yaw)
    ox, oy = o[0] - c[0], o[1] - c[1]
    lo_ = (cs * ox + sn * oy, -sn * ox + cs * oy)
    ld = (cs * d[0] + sn * d[1], -sn * d[0] + cs * d[1])
    tmin, tmax, ax = -1e9, 1e9, 0
    for i in (0, 1):
        if abs(ld[i]) < 1e-9:
            if abs(lo_[i]) > half[i]:
                return None
            continue
        t1, t2 = (-half[i] - lo_[i]) / ld[i], (half[i] - lo_[i]) / ld[i]
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin, ax = t1, i
        tmax = min(tmax, t2)
    if tmin > tmax or tmin < 0:
        return None
    return tmin, abs(ld[ax])


def main():
    rclpy.init(); n = rclpy.create_node('sim_scan_degrade', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    S = {'truth': None, 'cnt': 0, 'drop': 0, 'spk': 0, 'side': 0}
    n.create_subscription(String, '/ts/sim/truth', lambda m: S.__setitem__('truth', json.loads(m.data)), 10)

    def emit(m):
        d = rng.uniform(DELAY[0], DELAY[-1]) if ON and DELAY[-1] > 0 else 0.0
        if d <= 0:
            pub.publish(m); return
        box = {}

        def fire():
            box['t'].cancel(); pub.publish(m)
        box['t'] = n.create_timer(d, fire)

    def on_scan(m):
        if not ON:
            pub.publish(m); return
        r = np.array(m.ranges, dtype=np.float32)
        I = np.array(m.intensities, dtype=np.float32) if len(m.intensities) == len(r) else None
        t = S['truth']
        if t is not None:
            L = t['limo']; cy, sy = math.cos(L[2]), math.sin(L[2])
            o = (L[0] + LIDAR_X * cy, L[1] + LIDAR_X * sy)
            fl = [(k, t[k]) for k in ('holder', 'table') if t.get(k)]
            for i in range(len(r)):
                if not (r[i] > m.range_min and math.isfinite(r[i])):
                    continue
                a = L[2] + m.angle_min + i * m.angle_increment
                d = (math.cos(a), math.sin(a))
                for k, f in fl:
                    h = hit_box(o, d, f[:2], f[2], (SIZE[k][0] / 2, SIZE[k][1] / 2))
                    if h is None or abs(h[0] - r[i]) > 0.08:
                        continue
                    cosi = h[1]; rr = float(r[i]); kk, lo, hi = REFL[k]
                    gone = cosi <= min(hi, max(lo, kk * rr)) or (cosi < math.sin(math.radians(90 - GRAZE_DEG)) and rng.random() < GRAZE_P)
                    if gone:
                        r[i] = 0.0; S['drop'] += 1
                    elif I is not None:
                        I[i] = 11.0 if k == 'holder' else 42.0     # 검은 면은 약한 반사 (실물 refl_split 25 아래), 흰 면 47. 시뮬 원래 값은 전부 47 이라 식기함이 식탁으로 보임
                    break
        if rng.random() < SPIKE_P:
            idx = [i for i in range(len(r)) if r[i] > 0.0]
            for i in rng.sample(idx, min(len(idx), rng.choice((1, 2)))):
                r[i] = rng.uniform(0.15, 0.6); S['spk'] += 1
        if I is not None:
            I = np.where(r > 0.0, np.where(I > 0, I, 47.0), 0.0).astype(np.float32)
        m.ranges = r.tolist()
        if I is not None:
            m.intensities = I.tolist()
        emit(m)
        S['cnt'] += 1
        if S['cnt'] % 50 == 0:
            n.get_logger().info('장 %d: 검은·비스듬 빠짐 %d 빔, 튄 빔 %d 개 (누적)' % (S['cnt'], S['drop'], S['spk']))

    n.create_subscription(LaserScan, '/scan_raw', on_scan, qos_profile_sensor_data)
    n.get_logger().info('sim_scan_degrade %s spike_p=%.2f graze=%.0f°/%.1f refl(holder)=%s' % ('ON' if ON else 'OFF(통과)', SPIKE_P, GRAZE_DEG, GRAZE_P, REFL['holder']))
    rclpy.spin(n)


main()
