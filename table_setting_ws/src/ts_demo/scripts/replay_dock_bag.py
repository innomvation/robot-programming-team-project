"""실물 도킹 bag 재생: /scan + TF + /ts/dock/expected 로 예전 (624f7b1) 과 지금 ts_dock_detector 의 측정을 장마다 비교 (11/26 밤).

  python3 replay_dock_bag.py ~/limo_run_analysis/dockdiag_1126/dockdiag_1126_202503

줄마다: 로봇 앞뒤 (예상 주차 자리 기준 m) | 예전 옆면 점·옆면 옆·바깥선 옆 | 지금 옆면 점·옆면 옆·방향·바깥선 옆 (cm, 예상 옆면 줄에서 가구 쪽 +).
'지금 낼 옆' = 지금 노드가 낼 옆 (LateralFilter), 주차 자리 몸 안 라이다 점 수. '실물 detected' = bag 에 든 그때 노드의 발행값.
예상 주차 자리는 bag 끝의 map->odom 으로 odom 에 옮긴다 (도킹 중 위치 추정이 멈춰 있으면 같음).
"""
import sys, math, collections
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import tf2_ros
from rclpy.time import Time
from rclpy.duration import Duration
import os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'nav2'))
sys.path.insert(0, HERE)
import ts_dock_detector as dd
import test_dock_detector as T
old = T.load_old('624f7b1')
bag = os.path.expanduser(sys.argv[1])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
print({k: v for k, v in types.items()})
buf = tf2_ros.Buffer(cache_time=Duration(seconds=600))
msgs = []
cnt = collections.Counter()
while r.has_next():
    topic, data, t = r.read_next()
    cnt[topic] += 1
    m = deserialize_message(data, get_message(types[topic]))
    if topic in ('/tf', '/tf_static'):
        for tr in m.transforms:
            (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(tr, 'bag')
    else:
        msgs.append((t, topic, m))
print(dict(cnt))
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
expect = None; t0 = msgs[0][0]; LF = dd.LateralFilter(); nseen = 0; yaws = []
lastlog = 0
for t, topic, m in msgs:
    ts = (t - t0) * 1e-9
    if topic == '/ts/dock/expected':
        try:
            p = buf.transform(m, 'odom') if m.header.frame_id != 'odom' else m
        except Exception as e:
            p = None; print('expected 변환 실패', e)
        if p:
            expect = (p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)); LF.reset(); nseen = 0; yaws = []
        print('%6.2f expected %s (%.2f, %.2f, %.0f°) -> odom %s' % (ts, m.header.frame_id, m.pose.position.x, m.pose.position.y,
              math.degrees(yaw(m.pose.orientation)), None if not expect else '(%.2f, %.2f, %.0f°)' % (expect[0], expect[1], math.degrees(expect[2]))))
    elif topic in ('/detected_dock_pose', '/dock_pose') and ts - lastlog > 0.0:
        if expect and topic == '/detected_dock_pose':
            ex, ey, eh = expect
            dl = (m.pose.position.x-ex)*(-math.sin(eh)) + (m.pose.position.y-ey)*math.cos(eh)
            if cnt.get('_d', 0) % 10 == 0:
                print('%6.2f 실물 detected 옆 %+.1f cm, 방향 %+.1f°' % (ts, 100*dl, math.degrees(yaw(m.pose.orientation)-eh)))
            cnt['_d'] += 1
    elif topic == '/scan' and expect:
        try:
            tf = buf.lookup_transform('odom', m.header.frame_id, Time.from_msg(m.header.stamp))
            tb = buf.lookup_transform('base_link', m.header.frame_id, Time.from_msg(m.header.stamp))
            rb = buf.lookup_transform('odom', 'base_link', Time.from_msg(m.header.stamp)).transform.translation
        except Exception as e:
            continue
        rr = np.asarray(m.ranges, float); a = m.angle_min + m.angle_increment*np.arange(len(rr))
        ok = np.isfinite(rr) & (rr > max(m.range_min, 0.03)) & (rr < min(m.range_max, 3.0))
        px, py = rr[ok]*np.cos(a[ok]), rr[ok]*np.sin(a[ok])
        tt, ly = tf.transform.translation, yaw(tf.transform.rotation)
        wx = tt.x + math.cos(ly)*px - math.sin(ly)*py; wy = tt.y + math.sin(ly)*px + math.cos(ly)*py
        bt, by = tb.transform.translation, yaw(tb.transform.rotation)
        bx_ = bt.x + math.cos(by)*px - math.sin(by)*py; by_ = bt.y + math.sin(by)*px + math.cos(by)*py
        keep = ~((np.abs(bx_) < 0.171) & (np.abs(by_) < 0.12)); wx, wy = wx[keep], wy[keep]
        zo = old.measure(wx, wy, expect); zn = dd.measure(wx, wy, expect)
        ex, ey, eh = expect
        ra = (rb.x-ex)*math.cos(eh) + (rb.y-ey)*math.sin(eh)
        cnt['_s'] += 1
        sh = LF.update(ts, zn['z_side'], zn['z_out'])
        if zn['z_side'] is not None: nseen += 1
        if zn['dyaw'] is not None: yaws = (yaws + [zn['dyaw']])[-10:]
        nin = -1
        if sh is not None:
            hh = eh + (float(np.median(yaws)) if yaws else 0.0); off = 0.14
            fx, fy = ex - math.sin(eh) * (off + sh), ey + math.cos(eh) * (off + sh)
            px_, py_ = fx + math.sin(hh) * off, fy - math.cos(hh) * off
            nin = dd.points_in_footprint(wx, wy, px_, py_, hh)
        if cnt['_s'] % 5 == 0:
            f = lambda v: '  -  ' if v is None else '%+5.1f' % (100*v)
            if ts > 430: print('       지금 낼 옆 %s (%s), 옆면 본 수 %d, 주차 자리 몸 안 점 %d' % (f(sh), LF.mode, nseen, nin))
            print('%6.2f 로봇 앞뒤 %+.2f | 예전 옆면 %3d점 %s 바깥선 %s | 지금 옆면 %3d점 %s 방향 %s 바깥선 %s' % (
                ts, ra, zo['n_side'], f(zo['z_side']), f(zo['z_out']), zn['n_side'], f(zn['z_side']),
                '-' if zn['dyaw'] is None else '%+.1f°' % math.degrees(zn['dyaw']), f(zn['z_out'])))
