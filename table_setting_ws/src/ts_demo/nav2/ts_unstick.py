"""끼임 빠져나오기 (12/15 하민). 시뮬에서만 시험함, 실물 미확인. /cmd_vel 로 바로 보내 Nav2 충돌 감시를 거치지 않고, 뒤쪽은 지도에 있는 벽·가구만 안다
(사람·새 물건은 못 봄). 자동으로 켜지지 않는다: python3 ts_unstick.py --room <벽 지도.yaml> --home-room <home_1204.json> --furn <가구 map.yaml>
Nav2 가 목표를 받고도 바퀴 명령 0 으로 서 있고 가구·벽에 바짝 붙어 있으면
곧게 앞 또는 뒤로 천천히 빠진다. 회전 없음. 쓰는 정보는 실물에도 있는 것만: 추정 위치 (/ts/localizer/map_to_odom + 바퀴), 가구·벽 지도, 라이다.
  끼임   : navigate_to_pose 실행 중 + 단계가 arm 아님 + stall_s 동안 안 움직이고 Nav2 속도 명령이 0 + 틈 < near_m
  부탁   : /ts/unstick/request (JSON id) 가 오면 위 조건 없이 바로 (BT 가 도킹 실패 뒤 후진이 거부됐을 때). 답은 state 의 id·ok
  방향   : 길 내내 틈이 지금보다 slack_m 넘게 줄지 않고, 끝에서 gain_m 넘게 늘어나는 쪽. 짧은 쪽, 비슷하면 앞 (라이다가 봄). 뒤는 못 보므로 지도의 벽에 rear_wall_m 남아야 함
  멈춤   : 틈이 clear_m 이 되거나, 앞이 막히거나, 바퀴가 안 나가거나, /ts/demo/stop 이 오거나, 위치를 잃으면
  그래도 끼면 max_try 번까지, 그다음은 /ts/unstick/state 로 '도움 필요' 만 알리고 움직이지 않음"""
import argparse, json, math, time, numpy as np, cv2, yaml, rclpy
from action_msgs.msg import GoalStatusArray; from geometry_msgs.msg import PoseStamped, Twist; from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q; from sensor_msgs.msg import LaserScan; from std_msgs.msg import Empty, String
A = argparse.ArgumentParser(); A.add_argument('--furn'); A.add_argument('--room'); A.add_argument('--home-room'); A = A.parse_args()
stall_s, near_m, slack_m, gain_m, clear_m, rear_wall_m, v_max, d_max, max_try = 4., .06, .007, .03, .10, .06, .08, .45, 3
LX, LY = .161, .110      # LIMO 몸 반 (322 x 220 mm)
F = yaml.safe_load(open(A.furn))['furniture']; m = yaml.safe_load(open(A.room)); img = cv2.imread(A.room.replace('.yaml', '.pgm'), -1); h = json.load(open(A.home_room))['home_in_room_1204_map']
v, u = np.where(img < 90); X, Y = m['origin'][0] + (u + .5) * m['resolution'], m['origin'][1] + (img.shape[0] - v - .5) * m['resolution']
c, s = math.cos(h['yaw']), math.sin(h['yaw']); WALL = np.stack([c * (X - h['x']) + s * (Y - h['y']), -s * (X - h['x']) + c * (Y - h['y'])], 1)      # 홈 틀
def rect(f): c, s = math.cos(f['yaw']), math.sin(f['yaw']); w, d = f['w'] / 2, f['h'] / 2; t = np.linspace(-1, 1, 60); e = np.concatenate([np.stack([t * w, 0 * t + k * d], 1) for k in (-1, 1)] + [np.stack([0 * t + k * w, t * d], 1) for k in (-1, 1)]); return np.stack([f['x'] + c * e[:, 0] - s * e[:, 1], f['y'] + s * e[:, 0] + c * e[:, 1]], 1)
FURN = np.concatenate([rect(f) for f in F])
def body(P, p): c, s = math.cos(p[2]), math.sin(p[2]); d = P - np.array(p[:2]); return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
def gap(B, x=0.):      # 몸이 앞으로 x 갔을 때 점들과의 최소 틈 (겹치면 음수)
    if not len(B): return 9.
    a, b = np.abs(B[:, 0] - x) - LX, np.abs(B[:, 1]) - LY; o = np.hypot(np.maximum(a, 0), np.maximum(b, 0)); return float(np.where(np.maximum(a, b) > 0, o, np.maximum(a, b)).min())
def plan(Fb, Wb, Sb):      # -> (방향, 거리, 설명)
    g0 = min(gap(Fb), gap(Wb)); out = []; why = []
    for k in (1, -1):
        prev = None
        for d in np.arange(.03, d_max + .001, .03):
            fw = gap(Wb, k * d); g = min(gap(Fb, k * d), fw)
            if g < g0 - slack_m: why.append('%s %.0f cm 에서 틈 %.1f cm 로 줆' % ('앞' if k > 0 else '뒤', d * 100, g * 100)); break
            if k < 0 and fw < min(rear_wall_m, gap(Wb) - .0): why.append('뒤 벽 %.1f cm' % (fw * 100)); break
            if k > 0 and len(Sb) and ((np.abs(Sb[:, 1]) < LY + .01) & (Sb[:, 0] > LX) & (Sb[:, 0] < LX + d + .04)).sum() >= 3: why.append('앞 %.0f cm 안에 라이다 점' % (d * 100 + 4)); break
            prev = (d, g)
            if g >= clear_m: break
        if prev and prev[1] - g0 >= gain_m: out.append((prev[1] < clear_m, prev[0] + (.03 if k < 0 else 0), k, prev[0], prev[1]))
    if not out: return None, g0, '; '.join(why)
    b = min(out); return (b[2], b[3]), g0, '%s %.0f cm 가면 틈 %.1f → %.1f cm' % ('앞으로' if b[2] > 0 else '뒤로', b[3] * 100, g0 * 100, b[4] * 100)
def main():
    rclpy.init(); n = rclpy.create_node('ts_unstick'); S = dict(m2o=None, o=None, sc=None, run=False, ph='', lost=False, still=None, t_still=0., cmd=0., go=None, req=None, halt=False, tries=[], cool=0.); yw = lambda q: 2 * math.atan2(q.z, q.w); pub = n.create_publisher(Twist, '/cmd_vel', 10); sp = n.create_publisher(String, '/ts/unstick/state', 10)
    say = lambda k, t, **e: (n.get_logger().info('%s: %s' % (k, t)), sp.publish(String(data=json.dumps(dict(state=k, msg=t, **e), ensure_ascii=False))))
    def pose():
        a, o = S['m2o'], S['o']; c, s = math.cos(a[2]), math.sin(a[2]); return a[0] + c * o[0] - s * o[1], a[1] + s * o[0] + c * o[1], a[2] + o[2]
    def stop(): pub.publish(Twist()); S['go'] = None
    def nav(m):
        if abs(m.linear.x) > .005 or abs(m.angular.z) > .02: S['cmd'] = time.monotonic()
    def see(): p = pose(); Fb, Wb = body(FURN, p), body(WALL, p); return p, Fb, Wb[np.hypot(*Wb.T) < 1.2]
    def lidar():
        m = S['sc']
        if m is None or time.monotonic() - S['ts'] > 1.: return None
        R = np.asarray(m.ranges); a = m.angle_min + np.arange(len(R)) * m.angle_increment; ok = np.isfinite(R) & (R > .05) & (R < 1.5); return np.stack([.103 + R[ok] * np.cos(a[ok]), R[ok] * np.sin(a[ok])], 1)
    def tick():
        t = time.monotonic()
        if S['m2o'] is None or S['o'] is None: return
        p = pose()
        if S['go']:
            G = S['go']; d = math.dist(p[:2], G['p'][:2]); _, Fb, Wb = see(); g, L = min(gap(Fb), gap(Wb)), lidar(); ahead = G['k'] > 0 and (L is None or ((np.abs(L[:, 1]) < LY + .01) & (L[:, 0] > LX) & (L[:, 0] < LX + .05)).sum() >= 3)
            if d > G['last'] + .01: G['last'], G['tl'] = d, t
            if .3 < t - S['to'] < 3: G['tl'] = t; pub.publish(Twist()); return      # 늦으면 선 채 기다림
            end = '위치를 잃음' if S['lost'] else '바퀴 정보 끊김' if t - S['to'] >= 3 else '팔 단계' if S['ph'] == 'arm' else '정지 명령' if S['halt'] else '앞에 물체' if ahead else '바퀴가 안 나감' if t - G['tl'] > 2 else '틈이 줄어듦' if g < G['g'] - .015 else '다 옴' if d >= G['d'] else None
            if end: stop(); S['cool'] = t + 1.; S['still'] = None; say('끝', '%s, %.0f cm 움직임, 틈 %.1f cm' % (end, d * 100, g * 100), id=G['id'], ok=end == '다 옴' or (d >= .08 and g >= near_m)); return
            c = Twist(); c.linear.x = G['k'] * v_max; pub.publish(c); return
        if S['req'] is not None:
            q, t0 = S['req']; L = lidar()
            if t - t0 < 4 and (L is None or S['lost'] or t - S['to'] > .3): return      # 새 정보가 올 때까지 잠깐
            S['req'] = None; _, Fb, Wb = see()
            k, g0, why = plan(Fb, Wb, L) if L is not None and not S['lost'] and t - S['to'] <= .3 else (None, 0, '위치·라이다 정보가 늦음')
            if k is None: say('도움 필요', '곧게 빠질 길 없음 (%s)' % why, id=q, ok=False); return
            S['halt'] = False; S['go'] = dict(p=p, k=k[0], d=k[1], g=g0, last=0., tl=t, id=q); say('빠짐', 'BT 부탁, ' + why); return
        if S['still'] is None or math.dist(p[:2], S['still'][:2]) > .02 or abs(math.remainder(p[2] - S['still'][2], math.tau)) > .05 or not S['run'] or S['ph'] == 'arm' or t - S['cmd'] < .5: S['still'], S['t_still'] = p, t; return
        if t - S['t_still'] < stall_s or t < S['cool'] or S['lost'] or t - S['to'] > .5: return
        _, Fb, Wb = see(); g = min(gap(Fb), gap(Wb))
        if g > near_m: return      # 가구·벽에 붙은 게 아님 = 다른 까닭으로 선 것, 건드리지 않음
        S['tries'] = [q for q in S['tries'] if math.dist(q, p[:2]) < .6]; S['t_still'] = t
        if len(S['tries']) >= max_try: say('도움 필요', '%d번 빠져도 다시 낌, 틈 %.1f cm' % (max_try, g * 100)); S['cool'] = t + 10; return
        L = lidar()
        if L is None: return
        r, g0, why = plan(Fb, Wb, L)
        if r is None: say('도움 필요', '곧게 빠질 길 없음 (%s)' % why); S['cool'] = t + 10; return
        S['tries'].append(p[:2]); S['go'] = dict(p=p, k=r[0], d=r[1], g=g0, last=0., tl=t, id=None); S['halt'] = False; say('빠짐', why)
    def odom(m): S['o'] = (m.pose.pose.position.x, m.pose.pose.position.y, yw(m.pose.pose.orientation)); S['to'] = time.monotonic()
    def scan(m): S['sc'] = m; S['ts'] = time.monotonic()
    def halt(_): S['run'] = False; S['halt'] = True; S['req'] = None
    n.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', lambda m: S.__setitem__('m2o', (m.pose.position.x, m.pose.position.y, yw(m.pose.orientation))), 10); n.create_subscription(Odometry, '/odometry/filtered', odom, 10); n.create_subscription(LaserScan, '/scan', scan, Q)
    n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', lambda m: S.__setitem__('run', any(k.status in (1, 2) for k in m.status_list)), rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(Twist, '/cmd_vel_nav', nav, 10); n.create_subscription(String, '/ts/phase', lambda m: S.__setitem__('ph', m.data), 10); n.create_subscription(String, '/ts/localizer/state', lambda m: S.__setitem__('lost', bool(json.loads(m.data).get('lost'))), 10); n.create_subscription(Empty, '/ts/demo/stop', halt, 10)
    n.create_subscription(String, '/ts/unstick/request', lambda m: S['go'] or S.__setitem__('req', (json.loads(m.data)['id'], time.monotonic())), 10)
    n.create_timer(.05, tick); n.get_logger().info('가구 %d개, 벽 점 %d' % (len(F), len(WALL)))
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        if S['go'] and rclpy.ok(): stop()
if __name__ == '__main__': main()
