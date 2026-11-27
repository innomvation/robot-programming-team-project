#!/usr/bin/env python3
"""20:32 도킹 실패 시작 자세: 도킹 시작 (/ts/dock/expected 20:32:21.8) 때 로봇 자세를
(1) 지도 주차 자리 (expected, map) 기준, (2) 라이다 주차 자리 (/detected_dock_pose, odom) 기준으로 잼. 옆 + = 판 쪽 (왼쪽)."""
import math, pickle, sys, bisect, time
D = pickle.load(open(sys.argv[1], 'rb'))
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
o = D['/odometry/filtered']; ot = [x[0] for x in o]
m2o = D['/ts/localizer/map_to_odom']; mt = [x[0] for x in m2o]
det = D['/detected_dock_pose']; dt_ = [x[0] for x in det]
exp = D['/ts/dock/expected'][-1]
T = exp[0]
def near(ts, arr, t):
    i = min(bisect.bisect_left(ts, t), len(arr) - 1); return arr[i]
def rel(p, ref):
    dx, dy = p[0] - ref[0], p[1] - ref[1]; h = ref[2]
    return dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h), wrap(p[2] - h)
res = {}
for lab, t in (('도킹 시작', T),):
    od = near(ot, o, t); mo = near(mt, m2o, t)
    b = (od[2], od[3], od[4]); c, s = math.cos(mo[4]), math.sin(mo[4])
    mp = (mo[2] + c * b[0] - s * b[1], mo[3] + s * b[0] + c * b[1], wrap(mo[4] + b[2]))
    a, l, h = rel(mp, exp[2:])
    print('%s %s: 로봇 map (%.3f, %.3f, %.1f°), 지도 주차 자리 (%.3f, %.3f, %.1f°)' % (lab, time.strftime('%H:%M:%S', time.localtime(t)), mp[0], mp[1], math.degrees(mp[2]), exp[2], exp[3], math.degrees(exp[4])))
    print('  지도 기준: 앞뒤 %+.3f m, 옆 %+.3f m, 방향 %+.1f°' % (a, l, math.degrees(h)))
    dd = [x for x in det if t - 0.5 <= x[0] <= t + 1.5]
    for x in dd[:1] + dd[-1:]:
        a2, l2, h2 = rel(b, x[2:])
        print('  라이다 주차 자리 (%s, %+.2f s): 앞뒤 %+.3f m, 옆 %+.3f m, 방향 %+.1f°' % (x[1], x[0] - t, a2, l2, math.degrees(h2)))
    res = {'along': a, 'lat': l, 'dyaw': h}
# 도킹 끝 (마지막 명령) 자세: 라이다 주차 자리 기준
te = D['/cmd_vel'][-1][0]; od = near(ot, o, te); x = near(dt_, det, te)
a3, l3, h3 = rel((od[2], od[3], od[4]), x[2:])
print('도킹 끝 %s: 라이다 주차 자리 기준 앞뒤 %+.3f m, 옆 %+.3f m, 방향 %+.1f°' % (time.strftime('%H:%M:%S', time.localtime(te)), a3, l3, math.degrees(h3)))
