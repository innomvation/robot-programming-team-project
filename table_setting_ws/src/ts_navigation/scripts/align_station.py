#!/usr/bin/env python3
"""ArUco 자리 맞추기 2단계: 가르친 자리로 바퀴를 움직여 맞춘다 + BT 용 AlignToStation 액션 서버.

aruco_align.py 의 하위 명령으로 실행한다 (같은 폴더에 둔다):
  python3 aruco_align.py align holder_a [--dry-run]   # 한 번 맞추기 (실물은 'yes' 확인)
  python3 aruco_align.py serve [--dry-run]            # 액션 서버 /ts/align_to_station (align_server.py, ts_interfaces 필요)

측정은 aruco_align 의 view 가 켜져 있으면 그것에서 HTTP 로 읽고, 없으면 카메라를 직접 연다.
속도 명령은 설정의 cmd_vel_topic (실물 /cmd_vel Twist, 시뮬 /diffdrive_controller/cmd_vel TwistStamped).

맞추는 순서 (LIMO 는 차동 구동이라 옆으로 못 간다):
  1. 다가가기: 마커점좌우 -> 0 (제자리 회전), 앞뒤 -> 0 (직진/후진). 둘 다 튼튼한 값이라 P 제어로 바로 쓴다.
  2. 멈추고 check_frames 장 평균으로 판정. 회전 오차(약한 값, 평균)가 허용 안이면 성공.
  3. 회전 오차가 크면 = 마커 주위로 돌아 있는 것 = 좌우로 어긋남. "물러나기-비스듬히 돌기-앞으로-되돌기"
     (돌고-가고-돌기) 로 좌우를 옮긴 뒤 1번부터 다시. 움직임 총량 제한 안에서만 한다.
안전: 최대 속도, 시작 자리 기준 총 이동량 제한(명령 적분), 마커를 lost_timeout_s 넘게 놓치면 정지·실패,
      시간 제한, 어떤 경우든 끝나면 0 속도를 여러 번 보낸다. 취소되면 0 속도 + 멈춤 확인 뒤 '취소됨' 상태로 끝낸다.
"""
import math
import sys
import threading
import time

import numpy as np


def clip(x, lim):
    return max(-lim, min(lim, x))


def extract(status, station):
    """view/engine 상태에서 이 자리의 측정값. 아직 준비 안 됨이면 None."""
    st = (status or {}).get('station') or {}
    if not status.get('ok') or st.get('name') != station:
        return None
    if not st.get('taught'):
        return {'taught': False, 'seq': status.get('seq')}
    out = {'taught': True, 'seq': status.get('seq'), 'visible': bool(st.get('visible'))}
    if out['visible']:
        m = status['markers'][str(st['marker_id'])]
        out.update({
            'pt_fwd': st['pt_fwd_m'], 'pt_left': st['pt_left_m'],       # 튼튼함
            'fwd': st['fwd_m'], 'left': st['left_m'], 'turn': math.radians(st['turn_deg']),  # 약함 (PnP)
            'corr': st['correction'], 'dist': m['ahead_m'], 'corner_px': st['corner_px'],
        })
    return out


class AlignController:
    """측정값 -> 속도 명령. ROS 와 무관하게 시험할 수 있게 순수 계산만 한다.

    tick(meas, now) 를 control_hz 로 부르면 (v, w, 끝) 을 돌려준다. 끝은 None(진행 중) 또는 결과 dict.
    """
    WHAT = '마커'    # 안 보일 때 메시지에 쓰는 이름

    def __init__(self, cfg, now):
        self.c = cfg
        self.t0 = self.prev = self.state_t = now
        self.state = 'wait'
        self.odo = np.zeros(3)          # 시작 자리 기준 명령 적분 (x 앞, y 왼쪽, th 반시계)
        self.cmd = (0.0, 0.0)
        self.last = None                # 마지막으로 보인 측정
        self.last_seq = None
        self.last_vis_t = None
        self.ok_count = 0
        self.buf = []
        self.rounds = 0
        self.side_left = int(cfg['side_attempts'])
        self.segs = []
        self.seg_done = 0.0
        self.avg = None
        self.note = ''

    # -------------------------------------------------- 내부
    def _go(self, state, now):
        self.state, self.state_t = state, now
        self.ok_count = 0
        self.buf = []

    def _result(self, success, msg):
        a = self.avg or self.last or {}
        fwd = a.get('pt_fwd', float('nan'))
        left = a.get('left', float('nan'))
        turn = a.get('turn', float('nan'))
        return {'success': bool(success), 'distance_error_m': float(math.hypot(fwd, left)) if a else float('nan'),
                'angle_error_deg': float(math.degrees(turn)) if a else float('nan'), 'message': msg,
                'odo': self.odo.tolist(), 'errors': {'pt_fwd_m': fwd, 'pt_left_m': a.get('pt_left', float('nan')),
                                                      'left_m': left, 'turn_deg': math.degrees(turn) if a else float('nan')}}

    def _fail(self, msg):
        self.cmd = (0.0, 0.0)
        return 0.0, 0.0, self._result(False, msg)

    def _speed(self, err, k, lim, vmin, dead):
        """P 제어 + 최소 속도 (작은 명령에 바퀴가 안 도는 것 대비) + 허용 오차 안이면 0."""
        if abs(err) <= dead:
            return 0.0
        u = clip(k * err, lim)
        return math.copysign(max(abs(u), vmin), u)

    def _within_limits(self, odo):
        c = self.c
        return (abs(odo[0]) <= c['max_fwd_m'] + 1e-3 and abs(odo[1]) <= c['max_side_m'] + 1e-3
                and abs(math.degrees(odo[2])) <= c['max_turn_deg'] + 0.2)

    def _plan_side(self, now):
        """돌고-가고-돌기: 뒤로 b -> alpha 돌기 -> 앞으로 b/cos(alpha) -> (회전 오차 - alpha) 돌기.
        끝나면 옆으로 gy 만큼, 방향은 gth 만큼 바뀐다 (앞뒤는 그대로, 다가가기에서 다시 맞춘다)."""
        c, a = self.c, self.avg
        gy, gth = a['corr']['left_m'], math.radians(a['corr']['turn_deg'])
        if abs(gy) < 0.5 * c['tol_xy_m']:
            return '회전 %.1f° 가 남았지만 좌우 오차가 거의 없어 (측정이 엇갈림) 고칠 방법이 없음' % math.degrees(-gth)
        th0 = self.odo[2]
        # 비스듬히 갈 각도: side_alpha_deg 부터 5° 까지 줄여 가며, 예상 위치가 총량 제한 안인 첫 값을 쓴다
        # (각도가 크면 덜 물러나도 되지만 회전 제한에 걸리고, 작으면 더 물러나야 한다)
        plan = None
        for deg in np.arange(float(c['side_alpha_deg']), 4.99, -1.0):
            alpha = math.copysign(math.radians(deg), gy)
            b = abs(gy) / math.tan(abs(alpha))
            back = self.odo[:2] - b * np.array([math.cos(th0), math.sin(th0)])
            worst = [np.array([back[0], back[1], th0 + alpha]),
                     np.array([self.odo[0], self.odo[1] + gy, th0 + alpha]),
                     np.array([self.odo[0], self.odo[1] + gy, th0 + gth])]
            if all(self._within_limits(p) for p in worst):
                plan = (alpha, b)
                break
        if plan is None:
            b = abs(gy) / math.tan(math.radians(c['side_alpha_deg']))
            return ('좌우 %.1f cm 를 고치려면 뒤로 %.1f cm 이상·%.0f° 돌기가 필요해 이동 제한(앞뒤 %.0f cm, 좌우 %.0f cm, 회전 %.0f°)을 넘음'
                    % (gy * 100, b * 100, c['side_alpha_deg'], c['max_fwd_m'] * 100, c['max_side_m'] * 100,
                       c['max_turn_deg']))
        alpha, b = plan
        self.segs = [('lin', -b), ('ang', alpha), ('lin', b / math.cos(alpha)), ('ang', gth - alpha)]
        self.seg_done = 0.0
        self.note = '돌고-가고-돌기: 좌우 %+.1f cm, 회전 %+.1f° (뒤로 %.1f cm, %+.0f°)' % (
            gy * 100, math.degrees(gth), b * 100, math.degrees(alpha))
        self._go('side', now)
        return None

    # -------------------------------------------------- 한 번
    def tick(self, meas, now):
        c = self.c
        dt = max(0.0, now - self.prev)
        self.prev = now
        v0, w0 = self.cmd                       # 지난 명령을 적분 (실제 이동이 아니라 명령 기준)
        th = self.odo[2]
        self.odo += np.array([v0 * math.cos(th) * dt, v0 * math.sin(th) * dt, w0 * dt])

        fresh = meas is not None and meas.get('seq') is not None and meas.get('seq') != self.last_seq
        if fresh:
            self.last_seq = meas['seq']
            if not meas.get('taught', True):
                return self._fail('가르치지 않은 자리')
            if meas.get('visible'):
                self.last, self.last_vis_t = meas, now

        # ---- 공통 안전 검사
        if now - self.t0 > c['time_limit_s']:
            return self._fail('시간 초과 %.0f s' % c['time_limit_s'])
        if self.last_vis_t is None:
            if now - self.t0 > max(1.5, 3 * c['lost_timeout_s']):
                return self._fail('%s가 안 보임' % self.WHAT)
            self.cmd = (0.0, 0.0)
            return 0.0, 0.0, None
        if now - self.last_vis_t > c['lost_timeout_s']:
            return self._fail('%s를 %.1f s 넘게 놓침' % (self.WHAT, c['lost_timeout_s']))
        if not self._within_limits(self.odo):
            return self._fail('움직인 양이 제한을 넘음 (앞뒤 %.1f cm, 좌우 %.1f cm, 회전 %.1f°)' % (
                self.odo[0] * 100, self.odo[1] * 100, math.degrees(self.odo[2])))
        return self._step(meas, fresh, now)

    def _step(self, meas, fresh, now):
        """상태별 동작 (안전 검사를 지난 뒤). 측정 방식이 다르면 (라이다) 이것과 _result 만 바꾼다."""
        c = self.c
        m = self.last
        tol = c['tol_xy_m']
        v = w = 0.0
        if self.state == 'wait':
            if (abs(m['pt_fwd']) > c['max_fwd_m'] or abs(m['left']) > c['max_side_m']
                    or abs(math.degrees(m['turn'])) > c['max_turn_deg']):
                return self._fail('처음 오차가 너무 큼 (앞뒤 %.1f cm, 좌우 %.1f cm, 회전 %.1f°) — 다시 접근 필요' % (
                    m['pt_fwd'] * 100, m['left'] * 100, math.degrees(m['turn'])))
            self._go('approach', now)

        if self.state == 'approach':
            D = max(0.15, m['dist'])
            ang = m['pt_left'] / D                       # 마커가 보이는 방향 차이 (rad)
            w = self._speed(-ang, c['k_angular'], c['max_angular'], c['min_angular'], 0.4 * tol / D)
            v = self._speed(-m['pt_fwd'], c['k_linear'], c['max_linear'], c['min_linear'], 0.4 * tol)
            if abs(ang) > math.radians(3.0):
                v *= 0.3                                 # 방향이 많이 틀리면 먼저 돈다
            if fresh and meas.get('visible'):
                inside = abs(m['pt_fwd']) < tol and abs(m['pt_left']) < tol
                self.ok_count = self.ok_count + 1 if inside else 0
                if self.ok_count >= 2:
                    v = w = 0.0
                    self._go('settle', now)
        elif self.state in ('settle', 'settle_side'):
            if now - self.state_t >= c['settle_s']:
                if self.state == 'settle':
                    self._go('check', now)
                else:
                    self.rounds += 1
                    self._go('approach', now)
        elif self.state == 'check':
            if fresh and meas.get('visible'):
                self.buf.append(meas)
            if len(self.buf) >= int(c['check_frames']):
                keys = ('pt_fwd', 'pt_left', 'left', 'turn', 'fwd')
                a = {k: float(np.mean([b[k] for b in self.buf])) for k in keys}
                a['corr'] = {k: float(np.mean([b['corr'][k] for b in self.buf])) for k in ('fwd_m', 'left_m', 'turn_deg')}
                a['dist'] = float(np.mean([b['dist'] for b in self.buf]))
                self.avg = a
                if abs(a['pt_fwd']) > tol or abs(a['pt_left']) > tol:
                    self.rounds += 1
                    if self.rounds > 4:
                        return self._fail('다가가기를 5번 해도 허용 오차 안에 안 들어옴')
                    self._go('approach', now)
                elif abs(math.degrees(a['turn'])) <= max(c['tol_yaw_deg'], c['yaw_noise_deg']):
                    self.cmd = (0.0, 0.0)
                    return 0.0, 0.0, self._result(True, '맞춤 (%s)' % (self.note or '다가가기만'))
                elif self.side_left > 0:
                    self.side_left -= 1
                    why = self._plan_side(now)
                    if why:
                        return self._fail(why + ' — 다시 접근 필요')
                else:
                    return self._fail('회전 오차 %.1f° 가 허용 %.1f° 보다 큼 (돌고-가고-돌기 %d번 뒤)' % (
                        math.degrees(a['turn']), max(c['tol_yaw_deg'], c['yaw_noise_deg']), int(c['side_attempts'])))
        elif self.state == 'side':
            kind, amount = self.segs[0]
            remain = amount - self.seg_done
            if kind == 'lin':
                spd = clip(1.5 * remain, c['max_linear'])
                spd = math.copysign(max(abs(spd), c['min_linear']), remain)
                step = spd / float(c['control_hz'])
                done = abs(remain) <= abs(step) * 0.5 or abs(remain) < 5e-4
                v = 0.0 if done else spd
            else:
                spd = clip(2.0 * remain, c['max_angular'])
                spd = math.copysign(max(abs(spd), c['min_angular']), remain)
                step = spd / float(c['control_hz'])
                done = abs(remain) <= abs(step) * 0.5 or abs(remain) < math.radians(0.1)
                w = 0.0 if done else spd
            if done:
                self.segs.pop(0)
                self.seg_done = 0.0
                if not self.segs:
                    self._go('settle_side', now)
            else:
                self.seg_done += (v if kind == 'lin' else w) / float(c['control_hz'])
        self.cmd = (v, w)
        return v, w, None


# ---------------------------------------------------------------- ROS

def make_cmd_pub(node, cfg, dry):
    topic, stamped = cfg['cmd_vel_topic'], bool(cfg['cmd_vel_stamped'])
    if stamped:
        from geometry_msgs.msg import TwistStamped as Msg
    else:
        from geometry_msgs.msg import Twist as Msg
    pub = None if dry else node.create_publisher(Msg, topic, 10)
    last = {'t': 0.0}

    def send(v, w):
        msg = Msg()
        tw = msg.twist if stamped else msg
        if stamped:
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
        tw.linear.x, tw.angular.z = float(v), float(w)
        if pub is not None:
            pub.publish(msg)
        elif (v or w) and time.time() - last['t'] > 0.5:
            print('[dry-run] %s v=%+.3f m/s w=%+.3f rad/s' % (topic, v, w), flush=True)
            last['t'] = time.time()
    return send


def stop_robot(send, odom_state=None, hold_s=0.3):
    """0 속도를 보내고 멈춤을 확인한다. odom 이 있으면 속도가 거의 0 이 될 때까지 (최대 2 s)."""
    t0 = time.time()
    still_since = None
    while True:
        send(0.0, 0.0)
        now = time.time()
        if odom_state is not None and odom_state.get('t'):
            moving = abs(odom_state['v']) > 0.003 or abs(odom_state['w']) > 0.01
            still_since = None if moving else (still_since or now)
            if still_since and now - still_since >= 0.2 and now - t0 >= hold_s:
                return True
            if now - t0 > 2.0:
                return False
        elif now - t0 >= hold_s:
            return True
        time.sleep(0.05)


def run_align(cfg, feed, station, send, should_cancel=lambda: False, on_state=None, log=print,
              extract_fn=None, ctl_cls=None):
    """맞추기 한 번. 결과 dict (취소면 'canceled': True). 끝에는 반드시 0 속도.
    extract_fn / ctl_cls: 측정 방식별 (기본 ArUco = extract / AlignController, 라이다 = lidar_align 의 것)."""
    extract_fn = extract_fn or extract
    ctl_cls = ctl_cls or AlignController
    feed.select(station)
    ctl = None
    period = 1.0 / float(cfg['control_hz'])
    last_state = None
    out = None
    try:
        t_sel = time.time()
        while True:
            now = time.time()
            if should_cancel():
                out = {'canceled': True, 'success': False, 'message': '취소됨'}
                break
            meas = extract_fn(feed.get(), station)
            if ctl is None:
                if meas is None:
                    if now - t_sel > 3.0:
                        out = {'success': False, 'message': '측정값이 안 옴 (view/카메라 확인)'}
                        break
                    time.sleep(0.05)
                    continue
                ctl = ctl_cls(cfg, now)
            v, w, res = ctl.tick(meas, now)
            send(v, w)
            if ctl.state != last_state:
                last_state = ctl.state
                if on_state:
                    on_state(ctl.state)
                log('[align] %s 단계: %s %s' % (station, ctl.state, ctl.note if ctl.state in ('side', 'plan') else ''))
            if res is not None:
                out = res
                break
            time.sleep(max(0.0, period - (time.time() - now)))
    finally:
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.02)
    if ctl is not None:
        out.setdefault('odo', ctl.odo.tolist())
    out.setdefault('distance_error_m', float('nan'))
    out.setdefault('angle_error_deg', float('nan'))
    return out


def _odom_sub(node, cfg):
    if not cfg.get('odom_topic'):
        return None
    from nav_msgs.msg import Odometry
    st = {'t': 0.0, 'v': 0.0, 'w': 0.0}

    def cb(msg):
        st.update(t=time.time(), v=msg.twist.twist.linear.x, w=msg.twist.twist.angular.z)
    node.create_subscription(Odometry, cfg['odom_topic'], cb, 10)
    return st


def fmt_result(r):
    return ('%s: %s | 남은 오차 거리 %.1f cm, 각도 %.1f° | 명령 적분 이동 앞 %.1f cm, 왼쪽 %.1f cm, 회전 %.1f°' % (
        '성공' if r.get('success') else ('취소' if r.get('canceled') else '실패'), r.get('message'),
        r['distance_error_m'] * 100, r['angle_error_deg'],
        r.get('odo', [0, 0, 0])[0] * 100, r.get('odo', [0, 0, 0])[1] * 100, math.degrees(r.get('odo', [0, 0, 0])[2])))


def plugins(aa):
    """측정 모듈(aa)이 자기 측정값 읽기·제어기를 내놓으면 그것을 쓴다 (lidar_align). 없으면 ArUco 기본."""
    return {'extract_fn': getattr(aa, 'align_extract', None), 'ctl_cls': getattr(aa, 'AlignControllerCls', None)}


def cmd_align(cfg, args, aa):
    import rclpy
    if not args.dry_run and cfg['_profile'] == 'real' and not args.yes:
        if input("실물 LIMO 바퀴가 움직입니다 (최대 %.0f cm, %.0f°). 계속하려면 'yes': " % (
                cfg['max_fwd_m'] * 100, cfg['max_turn_deg'])).strip() != 'yes':
            print('취소함')
            return 1
    rclpy.init()
    node = rclpy.create_node('%s_cli' % getattr(aa, 'NODE_PREFIX', 'aruco_align'))
    send = make_cmd_pub(node, cfg, args.dry_run)
    odom = _odom_sub(node, cfg)
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spinning = {'on': True}

    def spin():   # odom 받기용. 끝낼 때 확실히 멈추도록 spin_once 반복
        while spinning['on']:
            ex.spin_once(timeout_sec=0.05)
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    feed = aa.StatusFeed(cfg, args.station)
    stop = {'flag': False}
    try:
        r = run_align(cfg, feed, args.station, send, lambda: stop['flag'], **plugins(aa))
    except KeyboardInterrupt:
        stop_robot(send, odom)
        r = {'canceled': True, 'success': False, 'message': 'Ctrl+C', 'distance_error_m': float('nan'),
             'angle_error_deg': float('nan')}
    stop_robot(send, odom)
    print(fmt_result(r), flush=True)
    feed.close()
    spinning['on'] = False
    th.join(timeout=1.0)
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if r.get('success') else 1


def main_cli(cfg, args, aa):
    if args.cmd == 'align':
        sys.exit(cmd_align(cfg, args, aa))
    import align_server   # BT 용 액션 서버 (ts_interfaces 필요)
    sys.exit(align_server.cmd_serve(cfg, args, aa))
