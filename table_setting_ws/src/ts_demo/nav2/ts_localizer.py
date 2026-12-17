#!/usr/bin/env python3
"""ts_localizer: LIMO 위치 추정 노드 (map->odom 을 내는 유일한 노드). 부팅 때부터 늘 켜 둔다.

REP-105: map->odom 은 위치 추정 부품이 낸다 (AMCL 과 같은 자리). 우리는 정적 지도·AMCL 이 없고, 등록한 가구(식기함·식탁)를
라이다 윤곽으로 다시 보고 위치를 고친다 (실행기 Runner.motion_track 과 같은 규칙을 이 노드로 꺼냄).

  python3 ts_localizer.py --config ~/ts_demo/config/demo_runner.yaml [--ros-args -p use_sim_time:=true]

들어오는 것
  /odometry/filtered        EKF (odom->base_link 자세)
  /scan                     가구 윤곽 판별 (geom_detect.detect)
  /initialpose              PoseWithCovarianceStamped (RViz '2D Pose Estimate', frame map). 사람이 위치를 맞춤 -> 바로 그 값
  /ts/localizer/correction  std_msgs/String JSON {x, y, yaw} = 실행기가 가구로 고친 map->odom (실행기가 돌 때)
  /ts/localizer/furniture   std_msgs/String JSON [{key, kind, center, yaw, dims, verified}] 실행기 등록 가구 (transient local)
  /ts/nav2/self_mask        std_msgs/String JSON 실행기 생존·상태 (active: 실행기가 주행 중이면 이 노드는 스스로 고치지 않음)
나가는 것
  /tf map->odom             20 Hz, AMCL 처럼 transform_tolerance 만큼 미래 시각 (Nav2 AMCL 문서 transform_tolerance)
  /ts/localizer/map_to_odom PoseStamped (frame map, pose = odom 원점의 map 좌표), 2 Hz + 바뀌면 바로 (앱용 작은 토픽, /tf 대신)
  /ts/localizer/state       std_msgs/String JSON {x, y, yaw, source, seq, lost, lost_why, last_reject, ...} 1 Hz 늘 (자세 전에도, x = null)
                            + 바뀌면 바로 (실행기가 사람이 맞춘 값을 따라감, 앱이 lost 를 보여 줌). source: start·restore·furniture·global·initialpose·runner
  /ts/nav2/furniture_map    OccupancyGrid (map 틀, transient local) 등록 가구 윤곽 -> Nav2 costmap furniture_layer
  /ts/localizer/furniture_markers  MarkerArray (map 틀) 1 Hz: 아는 가구(맵 + 실행기 등록) 상판·다리·이름. 실행기가 꺼져도 앱·RViz 에 보임.
                            ns 는 loc_furniture·loc_legs·loc_labels (실행기 /ts/demo/markers 의 furniture·legs·labels 와 안 겹침)

값이 튀지 않게: 내는 값(cur)은 목표값(target)으로 초당 max_rate_m·max_rate_deg 만큼만 다가간다. /initialpose 처럼 크게 바뀌면
(jump_m·jump_deg 넘게) 바로 바꾼다. Nav2 BT 는 1 Hz 로 길을 다시 계산하므로 (navigate_demo.xml RateController) 1 s 안에 새 길.

시작 값: 상태 파일(~/.config/ts_demo/localizer_state.yaml)이 restore_s(60 s) 안에 저장됐고, 마지막 확인(가구·사람·실행기가 고침)이
restore_confirm_s(600 s) 안이고, odom 이 거의 그대로(0.5 m·10°, 시각 안 되감김)면 그 값 (이 노드만 다시 켬). 아니면 실행기와 같은
가정 = LIMO 가 출발 자리(poses.yaml 의 start)에 있다 (출발 자리 기록이 없으면 map = odom). 틀렸으면 식기함·식탁이 함께 보일 때
전역 재위치(LocCore)가 고친다 (11/26 실물: 틀린 restore 값을 추적 문 0.3 m·15° 때문에 영영 못 고침).
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


SYM = {'holder': math.pi, 'table': math.pi / 2}     # demo_runner.sym_of 와 같음 (식기함 180°, 식탁 거의 정사각이라 90°)


def yaw_near(yaw, ref, sym):
    """yaw 를 sym 배수만큼 돌려 ref 에 가장 가깝게 (demo_runner.yaw_near 와 같음)."""
    return ref + ((yaw - ref + sym / 2) % sym - sym / 2)


def fit_rigid(q, p):
    """p ≈ R(th) q + t 인 (t, th) 최소제곱 (lidar_align.fit_rigid 와 같은 식, 그 파일 없이도 돌게 여기 둠)."""
    qc, pc = q.mean(axis=0), p.mean(axis=0)
    a, b = q - qc, p - pc
    th = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])), float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])))
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return pc - R @ qc, th


def v_holder(angle_min, angle_inc, ranges, dims=(0.6, 0.4)):
    """12/16 리드: 라이다 원본 점에서 앞 왼쪽(-10°~100°) 2 m 안의 V자 모서리(두 직선 변, 60~120°)를 식기함으로 본다.
    geom_detect 는 식기함을 잘 못 잡아 (11/28 45 장 중 6 장) 직접 찾는다. 긴 변 = dims[0] 방향.
    반환: 관측 후보 dict (center, yaw, dims, kind='holder') 또는 None"""
    R = np.asarray(ranges, float); ang = angle_min + angle_inc * np.arange(len(R))
    ok = np.isfinite(R) & (R > 0.05) & (R < 2.0) & (ang > math.radians(-10)) & (ang < math.radians(100))
    P = np.c_[R * np.cos(ang), R * np.sin(ang)][ok]
    if len(P) < 8:
        return None
    segs = [[P[0]]]
    for p in P[1:]:
        (segs[-1].append(p) if np.linalg.norm(p - segs[-1][-1]) < 0.08 else segs.append([p]))
    def resid(q):
        c = q.mean(0); return np.linalg.svd(q - c)[1][-1] / math.sqrt(len(q))
    best = None
    for sg in segs:
        sg = np.array(sg)
        if len(sg) < 8:
            continue
        a, b = sg[0], sg[-1]; ab = b - a
        dist = np.abs(ab[0] * (sg[:, 1] - a[1]) - ab[1] * (sg[:, 0] - a[0])) / max(np.linalg.norm(ab), 1e-6)
        k = int(dist.argmax())
        if dist[k] < 0.05 or k < 3 or len(sg) - k < 4:
            continue
        A, B = sg[:k + 1], sg[k:]
        if resid(A) > 0.015 or resid(B) > 0.015:
            continue
        apex = sg[k]; v1, v2 = a - apex, b - apex; l1, l2 = np.linalg.norm(v1), np.linalg.norm(v2)
        th = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(v1, v2) / l1 / l2)))))
        if not (60 <= th <= 120 and min(l1, l2) >= 0.12):
            continue
        u1, u2 = v1 / l1, v2 / l2
        if l1 < l2:
            u1, u2 = u2, u1                       # u1 = 긴 변 방향
        c = apex + u1 * dims[0] / 2 + u2 * dims[1] / 2
        cand = {'kind': 'holder', 'center': [float(c[0]), float(c[1])], 'yaw': math.atan2(u1[1], u1[0]),
                'dims': list(dims), 'apex': [float(apex[0]), float(apex[1])], 'legs': [round(max(l1, l2), 2), round(min(l1, l2), 2)]}
        if best is None or np.linalg.norm(apex) < np.linalg.norm(best['apex']):
            best = cand
    return best


class LocCore:
    """가구로 위치 고치기 (ROS 없음: 노드와 오프라인 시험 test_localizer_reloc.py 가 같이 씀).

    추적 (_track, 예전 규칙 그대로): 본 가구를 지금 자세로 map 에 옮겨 등록 가구 0.3 m·15° 안에서 짝짓고 0.3 m·15° 안만 고친다.
      -> 저장된 자세가 그보다 틀리면 영영 못 돌아온다 (11/26 19:13 실물: restore 뒤 '가구 n 개로 위치 고침' 한 줄도 없음).
    전역 재위치 (_global): 지금 자세를 쓰지 않고 식기함·식탁의 서로 거리·각 가구 방향(대칭 고려)으로 LIMO 자세를 푼다.
      두 가구 짝: 거리 차 glob_pair_tol 안 -> 강체 정합 -> 잔차·방향·치수 검사 -> 가장 많은 가구가 맞는 해 하나 (같은 표 수의 다른 해가
      있으면 애매로 버림). 가구 하나: 윤곽이 분명하고(모서리·다리 3+) 그 종류 등록이 하나이고 대칭 해 중 지금 방향에서 30° 안이 딱
      하나일 때만, 그리고 '잃음' 상태일 때만. 연속 장 (짝 2, 하나 3) 이 같은 map->odom 을 내야 받아들인다.
    잃음 (lost): 마지막으로 고친 뒤 lost_s 넘게 움직였거나, 가구가 보이는데 lost_s 넘게 계속 못 고침.
    """

    def __init__(self, L=None):
        L = L or {}
        g = lambda k, v: float(L.get(k, v))
        self.trk_m, self.trk_w = g('track_match_m', 0.3), math.radians(g('track_yaw_deg', 15.0))
        self.cor_m, self.cor_w = g('track_corr_m', 0.3), math.radians(g('track_corr_deg', 15.0))
        self.pair_tol = g('glob_pair_tol_m', 0.12)        # 두 가구 사이 거리: 본 것 vs 등록
        self.res_m = g('glob_res_m', 0.10)                # 정합 뒤 가구 가운데 잔차
        self.res_w = math.radians(g('glob_yaw_deg', 10.0))  # 정합 뒤 각 가구 방향 잔차 (대칭 고려)
        self.dims_m = g('glob_dims_m', 0.08)              # 본 치수 vs 등록 치수
        self.n_pair, self.n_single = int(g('glob_scans_pair', 2)), int(g('glob_scans_single', 3))
        self.agree_m, self.agree_w = g('glob_agree_m', 0.15), math.radians(g('glob_agree_deg', 5.0))
        self.win_s = g('glob_window_s', 6.0)
        self.single_w = math.radians(g('glob_single_yaw_deg', 30.0))
        self.lost_s = g('lost_s', 10.0)
        self.hist = []                     # [(t, map->odom, 'pair'|'single')] 전역 해 (연속 확인용)
        self.last_accept_t = None
        self.start_t = None
        self.move_s = 0.0                  # 마지막으로 고친 뒤 움직인 시간 (s)
        self.rej_first_t = self.rej_last_t = None
        self.reject = None                 # {'why': 문자열, ...숫자}
        self._log_t = 0.0
        # 11/28 리드: 출발 자리에서는 눈앞의 (가까운) 식기함을 기준으로 스스로 위치를 맞춘다. 돌지 않는다
        # 출발 자리는 매번 다를 수 있어 출발 자리 좌표는 안 쓴다. 상자 180° 대칭의 두 해는 식탁이 보이는 쪽으로 가린다
        self.start_tab_m, self.start_tab_gap_m = g('start_table_match_m', 1.0), g('start_table_gap_m', 1.0)
        self.start_tabs = []               # [(t, odom, 식탁 가운데 (LIMO 틀))]
        self.start_near_m = g('start_holder_near_m', 2.5)
        self.start_n, self.start_win = int(g('start_holder_scans', 3)), g('start_holder_window_s', 20.0)
        self.start_buf = []                # [(t, odom, map 자세)]

    def start_fix(self, now, o, obs, furn):
        """멈춰 있는 LIMO 앞의 식기함 하나로 map 자세를 푼다. start_win 안에 start_n 번 같은 해면 그 자세, 아니면 None.
        가까운 가구 = 식기함 (출발 자리 약속): 식기함보다 0.3 m 넘게 가까운 다른 가구가 보이면 쓰지 않는다."""
        keep = lambda h: (now - h[0] <= self.start_win and math.hypot(h[1][0] - o[0], h[1][1] - o[1]) < 0.03
                          and abs(wrap(h[1][2] - o[2])) < math.radians(3))     # 움직였으면 버림
        self.start_buf = [h for h in self.start_buf if keep(h)]
        self.start_tabs = [h for h in self.start_tabs if keep(h)] + [
            (now, tuple(o), (c['center'][0], c['center'][1])) for _, _, c in obs if c['kind'] == 'table']
        regs = [r for r in furn if r['kind'] == 'holder']
        dist = lambda cd: math.hypot(cd['center'][0], cd['center'][1])
        # 12/16 리드: 최종 배치 고정. 출발 자리에서 앞 왼쪽(0~100°) 2 m 안의 가장 가까운 V자 모서리 = 식기함.
        # 종류 분류·'가장 가까워야'·식탁 보임 조건은 뺀다. 상자 180° 대칭은 '출발 자리(poses start)에 가까운 해' 로 가린다
        if len(regs) != 1:
            return None
        left = lambda cd: -math.radians(10) <= math.atan2(cd['center'][1], cd['center'][0]) <= math.radians(100)
        holders = [cd for _, f, cd in obs if f.get('how') == 'corner' and left(cd) and dist(cd) <= 2.0]
        if not holders:
            return None
        cd = min(holders, key=dist)
        H = getattr(self, 'start_home', None) or (0.0, 0.0, 0.0)
        rg, sym, sols = regs[0], SYM['holder'], []
        for k in range(int(round(2 * math.pi / sym))):
            th = wrap(rg['yaw'] + k * sym - cd['yaw'])
            cx, cy = cd['center'][0], cd['center'][1]
            Q = (rg['center'][0] - (math.cos(th) * cx - math.sin(th) * cy),
                 rg['center'][1] - (math.sin(th) * cx + math.cos(th) * cy), th)
            sols.append((math.hypot(Q[0] - H[0], Q[1] - H[1]), Q))
        sols.sort(key=lambda x: x[0])
        if not sols or (len(sols) > 1 and sols[1][0] - sols[0][0] < 0.3):
            return None                    # 출발 자리로 두 해를 못 가림
        Q = sols[0][1]
        self.start_buf.append((now, tuple(o), Q))
        same = [h[2] for h in self.start_buf
                if math.hypot(h[2][0] - Q[0], h[2][1] - Q[1]) < 0.08 and abs(wrap(h[2][2] - Q[2])) < math.radians(5)]
        if len(same) < self.start_n:
            return None
        return (float(np.median([q[0] for q in same])), float(np.median([q[1] for q in same])),
                wrap(Q[2] + float(np.median([wrap(q[2] - Q[2]) for q in same]))))

    # ---- 잃음 판단 재료
    def note_accept(self, now):
        self.last_accept_t = now
        self.move_s = 0.0
        self.rej_first_t = self.rej_last_t = None

    def note_motion(self, now, v, w, dt):
        if self.start_t is None:
            self.start_t = now
        if abs(v) > 0.03 or abs(w) > 0.08:
            self.move_s += max(0.0, min(dt, 0.5))

    def _note_reject(self, now, why, **vals):
        self.reject = dict(why=why, t=round(now, 2), **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in vals.items()})
        if self.rej_first_t is None:
            self.rej_first_t = now
        self.rej_last_t = now

    def lost(self, now):
        if self.move_s > self.lost_s:
            return True
        return (self.rej_first_t is not None and now - self.rej_first_t > self.lost_s
                and self.rej_last_t is not None and now - self.rej_last_t < 3.0)

    def lost_why(self, now):
        if not self.lost(now):
            return ''
        base = '고친 지 %s, 움직인 시간 %.0f s' % (
            '%.0f s' % (now - self.last_accept_t) if self.last_accept_t is not None else '없음', self.move_s)
        if self.reject:
            r = self.reject
            base += ' / 마지막 거절: %s' % r['why']
        return base

    # ---- 판별 결과 -> 관측 [(물체 번호, 후보)] (LIMO 틀)
    @staticmethod
    def observations(det):
        obs = []
        for f in det['feats']:
            if f.get('how') not in ('corner', 'side', 'legs') or f.get('kind') not in ('holder', 'table'):
                continue
            for cd in f.get('ok') or []:
                if cd.get('kind') == f['kind'] and not cd.get('merged'):
                    obs.append((f, cd))
        groups = []                        # 같은 물체 (모서리·다리 특징 둘 다) 를 하나로: 가운데 0.3 m 안
        out = []
        for f, cd in obs:
            c = np.asarray(cd['center'], float)
            for gi, gc in enumerate(groups):
                if np.linalg.norm(c - gc) < 0.3:
                    break
            else:
                gi = len(groups)
                groups.append(c)
            out.append((gi, f, cd))
        return out

    # ---- 추적 (예전 _track 규칙)
    def track(self, now, target, o, det, obs):
        P = compose(target, o)
        pairs, near = [], None
        for _, f, cd in obs:
            w = compose(P, (cd['center'][0], cd['center'][1], cd['yaw']))
            best = None
            for i, rg in enumerate(self.furn):
                if rg['kind'] != cd['kind']:
                    continue
                dd = math.hypot(w[0] - rg['center'][0], w[1] - rg['center'][1])
                if best is None or dd < best[1]:
                    best = (i, dd)
            if best is None:
                continue
            if best[1] > self.trk_m:
                near = near or ('match_far', {'kind': cd['kind'], 'd_m': best[1], 'max_m': self.trk_m})
                continue
            if any(q[0] == best[0] for q in pairs):
                continue
            rg = self.furn[best[0]]
            yo = yaw_near(w[2], rg['yaw'], SYM[cd['kind']])
            if abs(yo - rg['yaw']) > self.trk_w:
                near = ('match_yaw', {'kind': cd['kind'], 'dyaw_deg': math.degrees(abs(yo - rg['yaw'])), 'max_deg': math.degrees(self.trk_w)})
                continue
            pairs.append((best[0], np.array(w[:2]), yo, rg))
        if not pairs:
            return None, near
        if len(pairs) >= 2:
            t, th = fit_rigid(np.array([q[1] for q in pairs]), np.array([q[3]['center'] for q in pairs], float))
            C = (float(t[0]), float(t[1]), float(th))
        else:
            _, c_, yo, rg = pairs[0]
            C = compose((rg['center'][0], rg['center'][1], rg['yaw']), inv((c_[0], c_[1], yo)))
        P2 = compose(C, P)
        dp, dw = math.hypot(P2[0] - P[0], P2[1] - P[1]), abs(wrap(P2[2] - P[2]))
        if dp > self.cor_m or dw > self.cor_w:
            return None, ('corr_big', {'n': len(pairs), 'dp_m': dp, 'dw_deg': math.degrees(dw)})
        # 가구 하나만 보이면 그 가구가 옮겨졌을 수도 있다: 확인된(실행기가 이번에 본) 가구이거나 고칠 양이 작을 때만
        if len(pairs) == 1 and not (pairs[0][3].get('verified') or (dp < 0.10 and dw < math.radians(5))):
            return None, ('single_unverified', {'dp_m': dp, 'dw_deg': math.degrees(dw)})
        Ph = (P[0] + 0.5 * (P2[0] - P[0]), P[1] + 0.5 * (P2[1] - P[1]), wrap(P[2] + 0.5 * wrap(P2[2] - P[2])))   # 한 장 잡음: 절반만
        msg = None
        if now - self._log_t > 10.0 or dp > 0.02 or dw > math.radians(1):
            msg = '가구 %d 개로 위치 고침: %.3f m, %.1f°' % (len(pairs), dp, math.degrees(dw))
            self._log_t = now
        return {'map_odom': compose(Ph, inv(o)), 'source': 'furniture', 'jump': False, 'log': msg}, None

    # ---- 전역: 지금 자세 없이 LIMO 자세 (map 틀) 후보
    def _support(self, Q, obs):
        """자세 Q 에서 맞는 물체 수·잔차 (물체마다 가장 잘 맞는 후보 하나)."""
        got, res = {}, {}
        for gi, _, cd in obs:
            w = compose(Q, (cd['center'][0], cd['center'][1], cd['yaw']))
            for rg in self.furn:
                if rg['kind'] != cd['kind'] or not self._dims_ok(cd, rg):
                    continue
                d = math.hypot(w[0] - rg['center'][0], w[1] - rg['center'][1])
                dy = abs(wrap(yaw_near(w[2], rg['yaw'], SYM[cd['kind']]) - rg['yaw']))
                if d <= self.res_m and dy <= self.res_w and (gi not in res or d < res[gi]):
                    got[gi], res[gi] = rg.get('key') or id(rg), d
        if len(set(got.values())) < len(got):          # 두 물체가 같은 등록 가구에 붙음 -> 그만큼 뺌
            return len(set(got.values())), max(res.values()) if res else 9.0
        return len(got), (max(res.values()) if res else 9.0)

    def _dims_ok(self, cd, rg):
        a, b = sorted(float(x) for x in cd.get('dims') or ()), sorted(float(x) for x in rg.get('dims') or ())
        return len(a) == 2 and len(b) == 2 and abs(a[0] - b[0]) <= self.dims_m and abs(a[1] - b[1]) <= self.dims_m

    def global_solve(self, target, o, obs, lost):
        """반환 (LIMO map 자세, 'pair'|'single', 정보) 또는 (None, None, 거절 이유)."""
        if not obs:
            return None, None, None
        hyps = []
        n_obj = len({gi for gi, _, _ in obs})
        if n_obj >= 2:
            for a in range(len(obs)):
                for b in range(len(obs)):
                    ga, _, ca = obs[a]
                    gb, _, cb = obs[b]
                    if ga >= gb:
                        continue
                    pa, pb = np.asarray(ca['center'], float), np.asarray(cb['center'], float)
                    d_obs = float(np.linalg.norm(pb - pa))
                    for i, ri in enumerate(self.furn):
                        for j, rj in enumerate(self.furn):
                            if i == j or ri['kind'] != ca['kind'] or rj['kind'] != cb['kind']:
                                continue
                            if not (self._dims_ok(ca, ri) and self._dims_ok(cb, rj)):
                                continue
                            qa, qb = np.asarray(ri['center'], float), np.asarray(rj['center'], float)
                            if abs(float(np.linalg.norm(qb - qa)) - d_obs) > self.pair_tol:
                                continue
                            t, th = fit_rigid(np.array([pa, pb]), np.array([qa, qb]))
                            Q = (float(t[0]), float(t[1]), wrap(th))
                            ok = True
                            for cd, rg in ((ca, ri), (cb, rj)):      # 각 가구 방향이 등록 방향과 맞나 (두 가구 사이 각)
                                yw = wrap(th + cd['yaw'])
                                if abs(wrap(yaw_near(yw, rg['yaw'], SYM[cd['kind']]) - rg['yaw'])) > self.res_w:
                                    ok = False
                            if ok:
                                sup, res = self._support(Q, obs)
                                if sup >= 2 and res <= self.res_m:
                                    hyps.append((sup, res, Q))
            if hyps:
                return self._pick(hyps, 'pair')
            if n_obj >= 2:
                why = ('global_pair_none', {'objects': n_obj})
                # 두 가구가 보이는데 맞는 짝 없음: 아래 한 가구로 넘어가지 않음 (가구 하나가 다른 물건일 수 있음)
                return None, None, why
        # 가구 하나: 잃었을 때만, 윤곽이 분명할 때만
        if not lost:
            return None, None, ('global_single_not_lost', {})
        strong = [(gi, f, cd) for gi, f, cd in obs
                  if (f['how'] == 'legs' and int(f.get('n_legs') or 0) >= 3)
                  or (f['how'] == 'corner' and cd.get('strict') and (f['sides']['a'][1] or f['sides']['b'][1]))]
        if not strong:
            return None, None, ('global_single_weak', {})
        P = compose(target, o)
        for gi, f, cd in strong:
            for rg in self.furn:
                if rg['kind'] != cd['kind'] or not self._dims_ok(cd, rg):
                    continue
                sym = SYM[cd['kind']]
                for k in range(int(round(2 * math.pi / sym))):
                    th = wrap(rg['yaw'] + k * sym - cd['yaw'])
                    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
                    t = np.asarray(rg['center'], float) - R @ np.asarray(cd['center'], float)
                    hyps.append((1, abs(wrap(th - P[2])), (float(t[0]), float(t[1]), th)))
        near = [h for h in hyps if h[1] <= self.single_w]
        far_ok = all(h[1] > math.pi - self.single_w or h in near for h in hyps)   # 다른 대칭 해는 지금 방향에서 멀어야
        distinct = self._clusters(near)
        if len(distinct) != 1 or not far_ok:
            return None, None, ('global_single_ambiguous', {'hyps': len(self._clusters(hyps)), 'near': len(distinct)})
        Q = distinct[0][2]
        return Q, 'single', {'support': 1}

    def _clusters(self, hyps):
        out = []
        for h in sorted(hyps, key=lambda h: (-h[0], h[1])):
            if not any(math.hypot(h[2][0] - g[2][0], h[2][1] - g[2][1]) < 0.3 and abs(wrap(h[2][2] - g[2][2])) < math.radians(10)
                       for g in out):
                out.append(h)
        return out

    def _pick(self, hyps, kind):
        cl = self._clusters(hyps)
        best = cl[0]
        if len(cl) > 1 and cl[1][0] >= best[0]:
            return None, None, ('global_ambiguous', {'hyps': len(cl), 'support': best[0]})
        return best[2], kind, {'support': best[0], 'res_m': best[1]}

    # ---- 한 장 처리: 반환 {'map_odom', 'source', 'jump', 'log'} 또는 None
    def update(self, now, target, o, det, furn):
        self.furn = furn
        obs = self.observations(det)
        tr, tr_why = self.track(now, target, o, det, obs)
        Q, gk, ginfo = self.global_solve(target, o, obs, self.lost(now))
        self.hist = [h for h in self.hist if now - h[0] <= self.win_s]
        glob = None
        if Q is not None:
            M = compose(Q, inv(o))
            agree = lambda A, B: math.hypot(A[0] - B[0], A[1] - B[1]) <= self.agree_m and abs(wrap(A[2] - B[2])) <= self.agree_w
            if self.hist and not agree(self.hist[-1][1], M):
                self.hist = []                     # 앞 장과 다른 해 -> 처음부터
            self.hist.append((now, M, gk))
            need = self.n_pair if gk == 'pair' else self.n_single
            if len(self.hist) >= need:
                Ms = [h[1] for h in self.hist[-need:]]
                glob = (float(np.mean([m[0] for m in Ms])), float(np.mean([m[1] for m in Ms])),
                        math.atan2(sum(math.sin(m[2]) for m in Ms), sum(math.cos(m[2]) for m in Ms)))
            else:
                ginfo = dict(ginfo, wait='%d/%d' % (len(self.hist), need))
        if glob is not None:
            dp, dw = math.hypot(glob[0] - target[0], glob[1] - target[1]), abs(wrap(glob[2] - target[2]))
            # map->odom 차이 = LIMO 자세 차이 (odom 이 같으므로). 추적 문 안이면 추적에 맡김 (튀지 않게)
            Pn, Pg = compose(target, o), compose(glob, o)
            dpr = math.hypot(Pn[0] - Pg[0], Pn[1] - Pg[1])
            if dpr > self.cor_m or dw > self.cor_w:
                self.hist = []
                return {'map_odom': glob, 'source': 'global', 'jump': True,
                        'log': '전역 재위치: 가구 %s (%s, %d 장, 맞는 가구 %d, 잔차 %.3f m) LIMO (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°), %.2f m, %.0f°' % (
                            '두 개 이상' if gk == 'pair' else '하나', gk, self.n_pair if gk == 'pair' else self.n_single,
                            ginfo.get('support', 0), ginfo.get('res_m', 0.0), Pn[0], Pn[1], math.degrees(Pn[2]),
                            Pg[0], Pg[1], math.degrees(Pg[2]), dpr, math.degrees(dw))}
        if tr is not None:
            return tr
        if obs:
            why, vals = tr_why or ('track_none', {})
            if ginfo is not None and Q is None:
                gw, gv = ginfo
                vals = dict(vals, **{'global': gw}, **{'g_' + k: v for k, v in gv.items()})
            elif Q is not None:
                vals = dict(vals, **{'global': 'wait ' + ginfo.get('wait', '')})
            self._note_reject(now, why, **vals)
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(HERE, '..', 'config', 'demo_runner.yaml'))
    args, ros_args = ap.parse_known_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_ros import TransformBroadcaster
    from rclpy.duration import Duration

    import demo_runner as dr                       # 설정 읽기·가구 판별 규칙을 실행기와 같게 (geo_spec, sym_of, yaw_near, load_cfgs)
    import geom_detect as gd

    cfg, _ = dr.load_cfgs(argparse.Namespace(config=args.config))
    G = cfg.get('geom') or {}
    L = cfg.get('localizer') or {}
    spec = dr.geo_spec(cfg)
    learned = dr.load_yaml(os.path.expanduser(G.get('learned_path', '~/.config/ts_demo/furniture_geom.yaml')))
    for k_, v_ in (learned or {}).items():
        if k_ in spec and isinstance(v_, dict):
            spec[k_].update({kk: v_[kk] for kk in ('legs', 'size', 'board_z') if v_.get(kk)})
    spec['table']['refl_split'] = float(L.get('refl_split', 25.0))   # 반사 색 경계 (ts_furniture_finder refl_split 과 같게)
    state_path = os.path.expanduser(L.get('state_path', '~/.config/ts_demo/localizer_state.yaml'))

    rclpy.init(args=[sys.argv[0]] + ros_args)

    class Localizer(Node):
        def __init__(self):
            super().__init__('ts_localizer')
            self.rate_hz = float(self.declare_parameter('tf_rate_hz', float(L.get('tf_rate_hz', 20.0))).value)
            self.tol = float(self.declare_parameter('transform_tolerance', float(L.get('transform_tolerance', 1.0))).value)
            self.max_v = float(L.get('max_rate_m', 0.10))
            self.max_w = math.radians(float(L.get('max_rate_deg', 6.0)))
            self.jump_m, self.jump_w = float(L.get('jump_m', 0.30)), math.radians(float(L.get('jump_deg', 15.0)))
            self.lock = threading.Lock()
            self.core = LocCore(L)             # 가구로 고치기·전역 재위치·잃음 판단 (ROS 없는 부분)
            self.confirm_t = 0.0                  # 마지막으로 위치가 확인된 (가구·사람·실행기가 고친) 벽시계 시각 -> 상태 파일
            self._odom_stamp = None
            self.odom = None                      # (x, y, yaw) odom->base_link
            self.odom_hist = []                   # [(시각, odom, |w|)] 최근 1 s
            self.scan = None
            self.target = self.cur = None         # map->odom (x, y, yaw)
            self.source, self.seq = 'none', 0
            self.runner = {'t': 0.0}
            self.phase = ''                       # BT 단계 (/ts/phase). 'idle' 일 때만 눈앞 식기함 맞춤
            self.last_corr_t = 0.0
            self.furn, self.furn_src = [], 'none'
            # 12/11 리드: 벽 = 로봇 위치, 가구 = 보이는 대로 바로 반영 (+ 지도 파일 저장). 쉬는 중 (BT idle) 에만.
            # 벽 지도 표 (ts_wall_reloc 와 같은 것) 를 못 읽으면 예전 동작 (가구로 로봇 위치를 고침) 만 한다
            FW = L.get('follow') or {}
            self.fw = {'fit_min': float(FW.get('wall_fit_min', 0.70)), 'med_max': float(FW.get('wall_med_max', 0.04)),
                       'n': int(FW.get('frames', 4)), 'agree_m': float(FW.get('agree_m', 0.04)), 'agree_w': math.radians(float(FW.get('agree_deg', 4.0))),
                       'move_m': float(FW.get('move_m', 0.03)), 'move_w': math.radians(float(FW.get('move_deg', 3.0))),
                       'move_furniture': bool(FW.get('move_furniture', False))}
            self.wall, self.follow_buf, self.wall_fit = None, {}, None
            try:
                import ts_wall_reloc as wr
                lk = os.path.expanduser(FW.get('wall_lookup', os.path.join(HERE, 'maps', 'wall_lookup_1204.npz')))
                if FW.get('enabled', True) and os.path.exists(lk):
                    Lk = wr.Lookup(lk)
                    hl = (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start'])
                    if hl is not None:
                        self.wall = (wr, Lk, compose(tuple(float(v) for v in hl), inv(Lk.home_room)))
            except Exception as e:  # noqa: BLE001
                print('벽 지도 표를 못 읽음 -> 가구 바로 반영 끔: %s' % e, flush=True)
            self._fmap_sig = None
            self._track_t = 0.0
            self._saved_t = 0.0
            self._last_pub = None
            self.tfb = TransformBroadcaster(self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.fmap_pub = self.create_publisher(OccupancyGrid, '/ts/nav2/furniture_map', latched)
            self.m2o_pub = self.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
            self.state_pub = self.create_publisher(String, '/ts/localizer/state', 10)
            self.mk_pub = self.create_publisher(MarkerArray, '/ts/localizer/furniture_markers', 10)
            # 가구 목록 (map 틀, JSON). BT 가 식기함 네 면·식탁 자리를 여기서 계산한다 (위치 추정과 같은 가구, 11/25)
            self.flist_pub = self.create_publisher(String, '/ts/localizer/furniture_list', latched)
            self._mk_n = 0
            self.seen = (0.0, [])                  # 12/11: 지금 라이다에 보이는 가구 (벽시계, [(kind, odom 자세, dims)]) -> 마커 loc_seen
            self.create_timer(1.0, self._pub_markers)
            self.create_subscription(Odometry, cfg['pose_topic'], self._on_odom, 20)
            self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._on_initialpose, 10)
            self.create_subscription(String, '/ts/localizer/correction', self._on_correction, 20)
            self.create_subscription(String, '/ts/localizer/furniture', self._on_furniture, latched)
            self.create_subscription(String, '/ts/nav2/self_mask', self._on_mask, 10)
            self.create_subscription(String, '/ts/phase', lambda m: setattr(self, 'phase', m.data), latched)
            # 11/26 실물: 가구로 위치 고치기(_slow -> _track, 파이썬 판별)가 부하에서 1~2 s 걸리면 한 스레드 실행기에서 _tick 이 그동안 못 돌아
            #   map->odom 이 1.8 s 늦어지고 Nav2 가 'extrapolation into the future' 로 목표를 버렸다. map->odom 발행은 따로 묶음(그룹)으로
            #   다른 스레드에서 돌린다 (MultiThreadedExecutor, 아래 main). 상태는 self.lock 으로 지킨다.
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            self.create_timer(1.0 / self.rate_hz, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
            # 상태는 1 Hz 로 늘 낸다 (앱이 VOLATILE 로 구독: 처음 8 s 조용하면 '모름'). 가구 판별에 안 막히게 따로 묶음
            self.create_timer(1.0, self._pub_state, callback_group=MutuallyExclusiveCallbackGroup())
            self.create_timer(0.5, self._slow)          # 구독 콜백과 같은 기본 그룹 (odom_hist 등을 동시에 고치지 않게)
            self._load_map_furniture()
            self.get_logger().info('ts_localizer: map->odom %.0f Hz, 미래 시각 %.2f s, 가구 %d 개 (%s)' % (
                self.rate_hz, self.tol, len(self.furn), self.furn_src))

        # ---- 입력
        def _on_odom(self, m):
            p = m.pose.pose
            new = (p.position.x, p.position.y, yaw_of(p.orientation))
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            prev, prev_t = self.odom, self._odom_stamp
            self._odom_stamp = t
            if prev is not None and self.target is not None and (
                    t < prev_t - 0.5 or (t - prev_t < 1.0 and (math.hypot(new[0] - prev[0], new[1] - prev[1]) > 0.5
                                                              or abs(wrap(new[2] - prev[2])) > math.radians(30)))):
                # odom 이 다시 시작함 (EKF 재시작·시계 되감김): LIMO 의 map 자세는 그대로 두고 map->odom 을 새 odom 에 맞춤
                with self.lock:
                    Pm = compose(self.cur, prev)
                    self.target = self.cur = compose(compose(self.target, prev), inv(new))
                    self.cur = compose(Pm, inv(new))
                self.odom_hist = []
                self.get_logger().warn('odom 이 튐 (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°): odom 재시작으로 보고 map 자세 유지' % (
                    prev[0], prev[1], math.degrees(prev[2]), new[0], new[1], math.degrees(new[2])))
            self.odom = new
            if prev_t is not None:
                self.core.note_motion(time.time(), m.twist.twist.linear.x, m.twist.twist.angular.z, t - prev_t)
            self.odom_hist.append((t, self.odom, abs(m.twist.twist.angular.z)))   # 라이다 찍은 시각의 odom 을 찾으려고 (1 s)
            while self.odom_hist and t - self.odom_hist[0][0] > 1.0:
                self.odom_hist.pop(0)
            if self.target is None:
                self._init_pose()

        def _init_pose(self):
            o = self.odom
            st = (dr.load_yaml(state_path) if os.path.exists(state_path) else {}) or {}
            why = self._restore_why_not(st, o)
            if why is None:
                self.confirm_t = float(st['confirm_t'])        # 확인 시각은 이어 감 (다시 켜기만 반복해 틀린 값이 계속 살아남지 않게)
                self._set(tuple(st['map_odom']), 'restore', jump=True)
                self.get_logger().info('시작: 저장된 위치 이어 씀 (%.0f s 전 저장, %.0f s 전 확인)' % (
                    time.time() - float(st['t']), time.time() - self.confirm_t))
                return
            if st:
                self.get_logger().warn('저장된 위치 안 씀: %s -> 출발 자리 가정, 가구 두 개가 보이면 전역 재위치' % why)
            home = (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start'])
            if home is not None:
                self._set(compose(tuple(home), inv(o)), 'start', jump=True)
                self.get_logger().info('시작: LIMO 가 출발 자리 %s 에 있다고 봄 (실행기와 같은 가정). 다르면 RViz 2D Pose Estimate' % cfg['start'])
            else:
                self._set((0.0, 0.0, 0.0), 'start', jump=True)
                self.get_logger().warn('출발 자리 %s 기록 없음 -> map = odom' % cfg['start'])

        def _restore_why_not(self, st, o):
            """상태 파일을 이어 써도 되나: 안 되면 이유 (문자열), 되면 None."""
            now = time.time()
            restore_s = float(L.get('restore_s', 60.0))                 # 저장 시각: 이 노드만 잠깐 다시 켠 경우
            confirm_s = float(L.get('restore_confirm_s', 600.0))        # 확인 시각: 가구·사람·실행기가 마지막으로 맞춘 지 10 분 안
            if not st.get('map_odom') or not st.get('odom'):
                return '파일 비었음'
            if now - float(st.get('t', 0)) > restore_s:
                return '오래됨 (%.0f s > %.0f s)' % (now - float(st.get('t', 0)), restore_s)
            if now - float(st.get('confirm_t', 0)) > confirm_s:
                return '마지막 확인이 %.0f s 전 (> %.0f s, 확인 기록 없으면 안 씀)' % (now - float(st.get('confirm_t', 0)), confirm_s)
            so = st['odom']
            dp = math.hypot(o[0] - so[0], o[1] - so[1])
            dw = abs(wrap(o[2] - so[2])) if len(so) > 2 else 0.0
            if dp > 0.5 or dw > math.radians(10):
                return 'odom 이 저장 때와 다름 (%.2f m, %.0f°): odom 재시작·LIMO 옮김' % (dp, math.degrees(dw))
            if st.get('odom_stamp') is not None and self._odom_stamp is not None and self._odom_stamp < float(st['odom_stamp']) - 1.0:
                return 'odom 시각이 저장 때보다 이름 (odom 재시작)'
            return None

        def _on_initialpose(self, m):
            if self.odom is None:
                self.get_logger().warn('/initialpose 받음, 아직 odom 없음 -> 무시')
                return
            p = m.pose.pose
            P = (p.position.x, p.position.y, yaw_of(p.orientation))
            fr = (m.header.frame_id or 'map').lstrip('/')
            if fr == 'odom':
                P = compose(self.target or (0.0, 0.0, 0.0), P)
            elif fr != 'map':
                self.get_logger().warn('/initialpose frame %s 는 모름 (map 또는 odom) -> 무시' % fr)
                return
            self._set(compose(P, inv(self.odom)), 'initialpose', jump=True)
            self.get_logger().info('2D Pose Estimate: LIMO = (%.2f, %.2f, %.0f°) map' % (P[0], P[1], math.degrees(P[2])))

        def _on_correction(self, m):
            try:
                d = json.loads(m.data)
                a = (float(d['x']), float(d['y']), float(d['yaw']))
            except (ValueError, KeyError, TypeError):
                return
            self.last_corr_t = time.time()
            if self.target is not None and math.hypot(a[0] - self.target[0], a[1] - self.target[1]) < 1e-4 \
                    and abs(wrap(a[2] - self.target[2])) < 1e-5:
                return
            self._set(a, 'runner')

        def _on_furniture(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            self.furn = [{'kind': f.get('kind'), 'center': [float(f['center'][0]), float(f['center'][1])], 'yaw': float(f['yaw']),
                          'dims': [float(x) for x in f['dims']], 'verified': bool(f.get('verified')), 'key': f.get('key'),
                          'number': f.get('number')}
                         for f in d if f.get('kind') in ('holder', 'table')]
            self.furn_src = 'runner'
            self._pub_fmap()

        def _on_mask(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            d['t'] = time.time()
            self.runner = d

        def runner_active(self):
            """실행기가 주행 중(또는 방금 자세를 고침)이면 이 노드는 스스로 고치지 않는다 (쓰는 쪽을 하나로)."""
            r = self.runner
            alive = time.time() - r.get('t', 0.0) < 1.5
            return (alive and (r.get('active') or r.get('nav2_drive'))) or time.time() - self.last_corr_t < 5.0

        # ---- 맵 파일 가구 (실행기가 안 돌 때 위치 고치기에 씀)
        def _load_map_furniture(self):
            path = os.path.expanduser(G.get('map_path', '~/.config/ts_demo/map.yaml'))
            if not G.get('use_map', True) or not os.path.exists(path):
                self._pub_fmap()
                return
            m = dr.load_yaml(path)
            home = (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start'])
            H = tuple(home) if home is not None else (0.0, 0.0, 0.0)
            self.core.start_home = H         # 12/16: 시작 위치 맞추기에서 180° 두 해를 가르는 기준
            out = []
            for f in m.get('furniture') or []:
                w = compose(H, (float(f['x']), float(f['y']), float(f['yaw'])))
                out.append({'kind': f['kind'], 'center': [w[0], w[1]], 'yaw': w[2], 'dims': [float(f['w']), float(f['h'])],
                            'verified': False, 'key': f.get('id'), 'number': f.get('number')})
            self.furn, self.furn_src = out, 'map ' + path
            self._pub_fmap()

        # ---- 값 바꾸기 (목표) / 내기 (지금 값)
        def _set(self, a, source, jump=False):
            with self.lock:
                a = (float(a[0]), float(a[1]), wrap(float(a[2])))
                big = self.cur is None or math.hypot(a[0] - self.cur[0], a[1] - self.cur[1]) > self.jump_m \
                    or abs(wrap(a[2] - self.cur[2])) > self.jump_w
                self.target = a
                if jump or big or self.cur is None:
                    self.cur = a
                self.source = source
                self.seq += 1
            if source in ('furniture', 'global', 'initialpose', 'runner', 'wall'):
                self.confirm_t = time.time()
                self.core.note_accept(self.confirm_t)
            self._pub_small(force=True)

        def _tick(self):
            if self.target is None:
                return
            dt = 1.0 / self.rate_hz
            with self.lock:
                c, t = self.cur, self.target
                dx, dy, dw = t[0] - c[0], t[1] - c[1], wrap(t[2] - c[2])
                d = math.hypot(dx, dy)
                s = min(1.0, self.max_v * dt / d) if d > 1e-9 else 1.0
                w = max(-self.max_w * dt, min(self.max_w * dt, dw))
                self.cur = (c[0] + dx * s, c[1] + dy * s, wrap(c[2] + w))
                cur = self.cur
            ts = TransformStamped()
            ts.header.stamp = (self.get_clock().now() + Duration(seconds=self.tol)).to_msg()
            ts.header.frame_id, ts.child_frame_id = 'map', 'odom'
            ts.transform.translation.x, ts.transform.translation.y = cur[0], cur[1]
            ts.transform.rotation.z, ts.transform.rotation.w = math.sin(cur[2] / 2), math.cos(cur[2] / 2)
            self.tfb.sendTransform(ts)
            if self._last_pub is None or math.hypot(cur[0] - self._last_pub[0], cur[1] - self._last_pub[1]) > 0.005 \
                    or abs(wrap(cur[2] - self._last_pub[2])) > math.radians(0.3):
                self._pub_small(force=True)

        def _pub_small(self, force=False):
            if self.cur is None:
                return
            cur, tgt = self.cur, self.target
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = cur[0], cur[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(cur[2] / 2), math.cos(cur[2] / 2)
            self.m2o_pub.publish(ps)
            self._last_pub = cur
            self._pub_state()

        def _pub_state(self):
            """/ts/localizer/state (1 Hz 타이머 + 바뀌면 바로). 자세 전이면 x·y·yaw·cur = null."""
            cur, tgt, now = self.cur, self.target, time.time()
            r = lambda v, n: None if v is None else round(v, n)
            lost = bool(self.core.lost(now))
            rej = self.core.reject
            self.state_pub.publish(String(data=json.dumps({
                'x': r(tgt and tgt[0], 4), 'y': r(tgt and tgt[1], 4), 'yaw': r(tgt and tgt[2], 5), 'source': self.source, 'seq': self.seq,
                'cur': None if cur is None else [round(cur[0], 4), round(cur[1], 4), round(cur[2], 5)],
                'runner_active': bool(self.runner_active()),
                'furniture': len(self.furn), 'furniture_src': self.furn_src, 't': round(now, 2),
                'lost': lost, 'lost_why': self.core.lost_why(now),
                'last_reject': rej, 'last_reject_age': None if not rej else round(now - rej['t'], 1),
                'confirm_age': None if not self.confirm_t else round(now - self.confirm_t, 1)}, ensure_ascii=False)))

        def _slow(self):
            self._pub_small()
            now = time.time()
            if self.core.lost(now):
                self.get_logger().warn('위치 잃음: %s %s' % (self.core.lost_why(now), json.dumps(self.core.reject, ensure_ascii=False)),
                                       throttle_duration_sec=10.0)
            if self.target is not None and time.time() - self._saved_t > 5.0 and self.odom is not None:
                self._saved_t = time.time()
                try:
                    dr.save_yaml(state_path, {'map_odom': list(self.target), 'odom': list(self.odom), 't': time.time(),
                                              'source': self.source, 'confirm_t': self.confirm_t, 'odom_stamp': self._odom_stamp})
                except OSError as e:
                    self.get_logger().warn('상태 저장 실패: %s' % e, throttle_duration_sec=60.0)
            if not self.runner_active():
                try:
                    self._track()
                except Exception as e:  # noqa: BLE001  (판별 하나 실패는 노드를 안 멈춤)
                    self.get_logger().warn('가구 위치 맞추기 오류: %s' % e, throttle_duration_sec=30.0)

        # ---- 가구로 위치 고치기 (Runner.motion_track 과 같은 규칙: 길이를 그대로 잰 변·모서리·다리, 등록 위치 0.3 m·15° 안)
        def _track(self):
            m = self.scan
            if m is None or self.target is None or not self.furn or not self.odom_hist:
                return
            # 11/25: 라이다를 찍은 시각의 odom 을 쓰고, 도는 중에 찍은 장은 안 쓴다. 예전엔 가장 최근 odom 과 짝지었고 도는 중에도 고쳐,
            # 대기 자리에서 0.8 rad/s 로 돈 뒤 map->odom 방향이 2~3.5° 틀어졌다가 멈춘 뒤 3 s 에 걸쳐 돌아옴 (Webots: odom 방향은 IMU 라
            # 참값과 0.02° 안). 그 사이 시작한 도킹이 끝 방향 -3~-5°, 옆 5 cm 로 밀림
            ts = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            near = min(self.odom_hist, key=lambda h: abs(h[0] - ts))
            if abs(near[0] - ts) > 0.1 or max(h[2] for h in self.odom_hist if abs(h[0] - ts) < 0.15) > 0.3:   # 0.1 이면 MPPI 의 작은 회전에도 다 버려 한 판 내내 못 고침 (EP 61). 0.3 rad/s = 한 장 1.7°, 절반만 반영
                return
            o = near[1]
            r = np.asarray(m.ranges, np.float32)
            inten = np.asarray(m.intensities, float) if len(m.intensities) == len(m.ranges) else None   # ts_furniture_finder 와 같게 반사 색도
            det = gd.detect(float(m.angle_min), float(m.angle_increment), r, cfg['lidar_x'], spec, inten=inten)
            now = time.time()
            # 12/11 리드: 지금 자리에서 보이는 가구는 앱·RViz 에 바로 보여야 한다. 위치 추정 값과 상관없게 odom 틀로 남긴다 (길 잃어도 LIMO 옆 제자리에 그려짐).
            # 저장 자리 (map.yaml) 나 위치 고치기에는 쓰지 않는다 (그건 아래 core.update·가구 다시 찾기 확인만)
            self.seen = (now, [(cd['kind'], compose(o, (cd['center'][0], cd['center'][1], cd['yaw'])), list(cd.get('dims') or ()))
                               for _, _, cd in self.core.observations(det)])
            with self.lock:
                target = self.target
            # 12/11 15:1x: 벽으로 로봇 위치 맞추기는 주행 중에도 늘 한다 (벽은 안 움직임). 예전에는 idle 에서만 해서 주문 중에는
            #   가구 0.3 m 문턱 (match_far) 에 걸려 아무도 위치를 안 고쳐 오차가 쌓였다 (15:09 '위치 잃음' 2 분, 도킹 어긋남). 가구 옮기기만 idle 에서
            # 12/11 15:5x: 가구 옮기기는 기본으로 끔 (follow.move_furniture). 15:47 로봇 위치가 틀린 채로 쉬는 동안 식기함을 12 cm 잘못 옮겨
            #   저장 → 다음 주문 도킹 거부·빠지기 막힘. 로봇 위치를 벽으로 맞추기와 보이는 가구 표시 (loc_seen) 는 그대로
            if self.wall is not None and self._follow(now, o, m, det, target,
                                                      move_furniture=self.fw['move_furniture'] and self.phase in ('idle', '')):
                return                             # 벽으로 로봇 위치를 정함 -> 아래 '가구로 로봇 위치 고치기' 는 안 함
            if self.phase == 'idle':               # 11/28: 대기 중 (멈춰 있음) 이면 눈앞의 식기함을 기준으로
                obs_s = list(self.core.observations(det))
                hv = v_holder(float(m.angle_min), float(m.angle_increment), m.ranges)   # 12/16 리드: 앞 왼쪽 V자 = 식기함
                if hv is not None:
                    obs_s.append((None, {'how': 'corner'}, hv))
                Q = self.core.start_fix(now, o, obs_s, self.furn)
                if Q is not None:
                    P = compose(target, o)
                    dp, dw = math.hypot(Q[0] - P[0], Q[1] - P[1]), abs(wrap(Q[2] - P[2]))
                    if dp > 0.05 or dw > math.radians(3):
                        self.get_logger().warn('눈앞의 식기함 기준으로 위치 맞춤: (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°)' % (
                            P[0], P[1], math.degrees(P[2]), Q[0], Q[1], math.degrees(Q[2])))
                    self._set(compose(Q, inv(o)), 'furniture', jump=True)
                    return
            res = self.core.update(now, target, o, det, self.furn)
            if res is None:
                return
            if res['log']:
                self.get_logger().info(res['log']) if res['source'] != 'global' else self.get_logger().warn(res['log'])
            self._set(res['map_odom'], res['source'], jump=res['jump'])

        # ---- 12/11: 벽으로 로봇 위치, 보이는 가구는 바로 그 자리로
        def _follow(self, now, o, m, det, target, move_furniture=True):
            """벽 지도에 스캔이 잘 맞으면 (fit_min·med_max, ts_wall_reloc 와 같은 기준) 그 자세를 로봇 위치로 하고, 본 가구가
            frames 장 연속 agree 안에서 같은 자리면 저장 자리와 move_m·move_deg 넘게 다를 때 그 자리로 옮긴다 (+ 지도 파일).
            벽이 잘 안 맞으면 False (예전처럼 가구로 로봇 위치를 고침)."""
            wr, Lk, T = self.wall
            r = np.asarray(m.ranges, float)
            ang = m.angle_min + m.angle_increment * np.arange(len(r))
            ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
            pts = np.stack([float(cfg['lidar_x']) + r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], 1)
            pts = pts[::max(1, len(pts) // 400)]
            if len(pts) < 100:
                return False
            P = compose(target, o)
            g = compose(inv(T), P)
            x, y, t, fit, med = wr.icp(Lk, pts, g[0], g[1], g[2])
            self.wall_fit = (round(fit, 3), round(med, 3))
            if fit < self.fw['fit_min'] or med > self.fw['med_max']:
                return False
            Pw = compose(T, (x, y, t))
            dp, dw = math.hypot(Pw[0] - P[0], Pw[1] - P[1]), abs(wrap(Pw[2] - P[2]))
            if dp > 0.02 or dw > math.radians(1.0) or self.core.lost(now):
                self._set(compose(Pw, inv(o)), 'wall', jump=dp > self.jump_m or dw > self.jump_w)
            else:
                self.core.note_accept(now)         # 벽과 맞음 = 위치 확인 (잃음 판단 초기화)
                self.confirm_t = now
            changed = []
            if not move_furniture:
                return True                        # 주문 중: 로봇 위치만 (가구 자리는 그대로)
            for _, _, cd in self.core.observations(det):
                same = [i for i, f in enumerate(self.furn) if f['kind'] == cd['kind']]
                if not same:
                    continue
                w = compose(Pw, (cd['center'][0], cd['center'][1], cd['yaw']))
                i = min(same, key=lambda j: math.hypot(self.furn[j]['center'][0] - w[0], self.furn[j]['center'][1] - w[1]))
                f = self.furn[i]
                yw = yaw_near(w[2], f['yaw'], SYM[cd['kind']])
                key = f.get('key') or f['kind']
                buf = [h for h in self.follow_buf.get(key, []) if now - h[0] < 5.0
                       and math.hypot(h[1] - w[0], h[2] - w[1]) < self.fw['agree_m'] and abs(wrap(h[3] - yw)) < self.fw['agree_w']]
                buf.append((now, w[0], w[1], yw))
                self.follow_buf[key] = buf[-self.fw['n']:]
                if len(buf) < self.fw['n']:
                    continue
                cx, cy = float(np.mean([h[1] for h in buf])), float(np.mean([h[2] for h in buf]))
                cyaw = wrap(yw + float(np.mean([wrap(h[3] - yw) for h in buf])))
                if math.hypot(cx - f['center'][0], cy - f['center'][1]) > self.fw['move_m'] or abs(wrap(cyaw - f['yaw'])) > self.fw['move_w']:
                    changed.append('%s (%.2f, %.2f) -> (%.2f, %.2f)' % (key, f['center'][0], f['center'][1], cx, cy))
                    f['center'], f['yaw'], f['verified'] = [cx, cy], cyaw, True
                elif not f.get('verified'):
                    f['verified'] = True
            if changed:
                self.get_logger().warn('가구 자리 바로 반영 (벽 fit %.2f): %s' % (fit, ', '.join(changed)))
                self._pub_fmap()
                self._save_map_file()
            return True

        def _save_map_file(self):
            try:
                import furniture_prior as fp
                path = os.path.expanduser(G.get('map_path', '~/.config/ts_demo/map.yaml'))
                H = tuple(float(v) for v in (dr.load_yaml(cfg['poses_path']).get('poses') or {}).get(cfg['start']))
                items = [{'key': f.get('key') or f['kind'], 'kind': f['kind'], 'x': f['center'][0], 'y': f['center'][1], 'yaw': f['yaw'],
                          'dims': f['dims'], 'number': f.get('number'), 'frames_agreed': self.fw['n']} for f in self.furn]
                fp.save_map(path, fp.map_doc(items, H, by='ts_localizer follow (벽 기준 바로 반영)'))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn('지도 파일 저장 실패: %s' % e, throttle_duration_sec=30.0)

        # ---- 아는 가구 -> RViz·앱 마커 (실행기 marker_items 와 같은 모양, map 틀, 1 Hz)
        def _pub_markers(self):
            fz = float(cfg.get('floor_z', -0.105))
            stamp = self.get_clock().now().to_msg()
            arr = MarkerArray()
            dl = Marker()
            dl.action = Marker.DELETEALL                # 가구가 줄면 예전 것이 남지 않게
            dl.header.frame_id = 'map'
            arr.markers.append(dl)

            def mk(ns, i, typ, x, y, z, yaw, sx, sy, sz, rgba, text=''):
                m = Marker()
                m.header.frame_id, m.header.stamp, m.ns, m.id, m.type, m.action = 'map', stamp, ns, i, typ, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
                m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
                m.color.r, m.color.g, m.color.b, m.color.a = [float(c) for c in rgba]
                m.text = text
                arr.markers.append(m)
            for i, f in enumerate(self.furn):
                ks = spec.get(f['kind']) or {}
                zb, zt = [float(x) for x in (ks.get('board_z') or (0.09, 0.162))]
                c, y = f['center'], f['yaw']
                rgb = (0.55, 0.35, 0.2) if f['kind'] == 'holder' else (0.5, 0.5, 0.5)
                mk('loc_furniture', i, Marker.CUBE, c[0], c[1], fz + (zb + zt) / 2, y, f['dims'][0], f['dims'][1], zt - zb,
                   rgb + (0.9 if f.get('verified') else 0.5,))
                legs = ks.get('legs')
                if legs:
                    for j, q in enumerate(dr.rect_corners(c, y, [float(legs[0]), float(legs[1])])):
                        mk('loc_legs', i * 4 + j, Marker.CYLINDER, q[0], q[1], fz + zb / 2, 0.0, 0.058, 0.058, zb, (1.0, 1.0, 1.0, 0.9))
                label = '식기함' if f['kind'] == 'holder' else '식탁%s' % (f.get('number') or '')
                label += '' if f.get('verified') else (' (맵)' if self.furn_src.startswith('map') else ' (확인 전)')
                mk('loc_labels', i, Marker.TEXT_VIEW_FACING, c[0], c[1], fz + zt + 0.12, 0.0, 0.0, 0.0, 0.08, (1.0, 1.0, 1.0, 1.0), label)
            # 지금 보이는 가구 (odom 틀, 하늘색 테두리 느낌의 옅은 상자 + '보임' 이름). 2 s 넘게 못 봤으면 안 냄 (앱은 3 s 붙잡았다 지움)
            t_seen, seen = self.seen
            if time.time() - t_seen < 2.0:
                for i, (kind, w, dims) in enumerate(seen):
                    if len(dims) < 2:
                        dims = [0.6, 0.4] if kind == 'holder' else [0.65, 0.61]
                    mk('loc_seen', i, Marker.CUBE, w[0], w[1], fz + 0.13, w[2], dims[0], dims[1], 0.02, (0.1, 0.75, 0.95, 0.55))
                    mk('loc_seen_labels', i, Marker.TEXT_VIEW_FACING, w[0], w[1], fz + 0.3, 0.0, 0.0, 0.0, 0.08, (0.1, 0.75, 0.95, 1.0),
                       ('식기함' if kind == 'holder' else '식탁') + ' (보임)')
                for mm in arr.markers:
                    if mm.ns in ('loc_seen', 'loc_seen_labels'):
                        mm.header.frame_id = 'odom'
            self.mk_pub.publish(arr)

        # ---- 가구 윤곽 -> OccupancyGrid (nav2_client.publish_furniture 에서 옮김)
        def _pub_fmap(self):
            rects = [(np.asarray(f['center'], float), float(f['yaw']), f['dims']) for f in self.furn]
            sig = tuple((round(float(c[0]), 3), round(float(c[1]), 3), round(y, 3), tuple(dm)) for c, y, dm in rects)
            if sig == self._fmap_sig:
                return
            self._fmap_sig = sig
            self.flist_pub.publish(String(data=json.dumps(
                [{'kind': f['kind'], 'center': [float(f['center'][0]), float(f['center'][1])], 'yaw': float(f['yaw']),
                  'dims': [float(x) for x in f['dims']], 'number': f.get('number'), 'key': f.get('key')} for f in self.furn])))
            res = 0.05
            pad = float((cfg.get('nav') or {}).get('furniture_pad_m', 0.0))
            if rects:
                C = np.array([c for c, _, _ in rects], float)
                lo, hi = C.min(axis=0) - 1.5, C.max(axis=0) + 1.5
            else:
                lo, hi = np.array([-1.0, -1.0]), np.array([1.0, 1.0])
            nx, ny = int(math.ceil((hi[0] - lo[0]) / res)), int(math.ceil((hi[1] - lo[1]) / res))
            gx, gy = np.meshgrid(lo[0] + (np.arange(nx) + 0.5) * res, lo[1] + (np.arange(ny) + 0.5) * res)
            occ = np.zeros((ny, nx), bool)
            for c, y, dm in rects:
                dx, dy = gx - c[0], gy - c[1]
                lx, ly = np.cos(y) * dx + np.sin(y) * dy, -np.sin(y) * dx + np.cos(y) * dy
                occ |= (np.abs(lx) <= dm[0] / 2 + pad) & (np.abs(ly) <= dm[1] / 2 + pad)
            g = OccupancyGrid()
            g.header.frame_id = 'map'
            g.header.stamp = self.get_clock().now().to_msg()
            g.info.resolution = res
            g.info.width, g.info.height = nx, ny
            g.info.origin.position.x, g.info.origin.position.y = float(lo[0]), float(lo[1])
            g.info.origin.orientation.w = 1.0
            g.data = np.where(occ, 100, 0).astype(np.int8).ravel().tolist()
            self.fmap_pub.publish(g)

    node = Localizer()
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=3)     # map->odom (_tick) 이 가구 판별(_slow) 에 막히지 않게
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):    # Ctrl-C / SIGTERM (limo_jazzy.sh loc-down)
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
