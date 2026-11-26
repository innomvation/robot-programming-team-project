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
  /ts/nav2/self_mask        std_msgs/String JSON 예전 실행기 생존·상태 (state 의 runner_active 표시만. 고치기는 늘 함)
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


class LocCore:
    """가구로 위치 고치기 (ROS 없음: 노드와 오프라인 시험 test_localizer_reloc.py 가 같이 씀).

    추적 (_track, 예전 규칙 그대로): 본 가구를 지금 자세로 map 에 옮겨 등록 가구 0.3 m·15° 안에서 짝짓고 0.3 m·15° 안만 고친다.
      -> 저장된 자세가 그보다 틀리면 영영 못 돌아온다 (11/26 19:13 실물: restore 뒤 '가구 n 개로 위치 고침' 한 줄도 없음).
    전역 재위치 (_global): 지금 자세를 쓰지 않고 식기함·식탁의 서로 거리·각 가구 방향(대칭 고려)으로 LIMO 자세를 푼다.
      두 가구 짝: 거리 차 glob_pair_tol 안 -> 강체 정합 -> 잔차·방향·치수 검사 -> 가장 많은 가구가 맞는 해 하나 (같은 표 수의 다른 해가
      있으면 애매로 버림). 가구 하나: '잃음' 상태이고 윤곽이 분명하고 (직각 두 변·두 끝 다 본 한 변·다리 3+) 지금 값에서
      0.3 m·10° 안 해가 딱 하나일 때만 (작은 고침). 연속 장 (짝 2, 하나 3) 이 같은 map->odom 을 내야 받아들인다.
    잃음 (lost): 마지막으로 고친 뒤 lost_s 넘게 움직였거나, 가구가 보이는데 lost_s 넘게 계속 못 고침.
    """

    def __init__(self, L=None, spec=None):
        L = L or {}
        sp = spec or {'holder': {'size': [0.60, 0.40], 'tol_m': 0.03}, 'table': {'size': [0.65, 0.61], 'tol_m': 0.03}}
        self.kdims = {k: ([float(x) for x in sp[k]['size']], float(sp[k].get('tol_m', 0.03))) for k in ('holder', 'table')}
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
        self.single_m = g('glob_single_m', 0.30)        # 가구 하나: 지금 값에서 이만큼 안만 (잃음일 때)
        self.single_w = math.radians(g('glob_single_deg', 10.0))
        self.single_fit = g('glob_single_fit_m', 0.05)  # 잰 변 길이 vs 등록 치수
        self.lost_s = g('lost_s', 10.0)
        self.second_m = g('glob_second_margin_m', 0.05)   # 둘째 해 잔차가 첫째보다 이만큼 넘게 나빠야 (같은 표 수일 때)
        self.big_w = math.radians(g('glob_big_deg', 45.0))  # 이보다 크게 도는 전역 재위치는 멈춰 있을 때 + 연속 3 장만
        self.n_big = int(g('glob_scans_big', 3))
        self.last_move_t = None
        self.hist = []                     # [(t, map->odom, 'pair'|'single')] 전역 해 (연속 확인용)
        self.last_accept_t = None
        self.start_t = None
        self.move_s = 0.0                  # 마지막으로 고친 뒤 움직인 시간 (s)
        self.rej_first_t = self.rej_last_t = None
        self.reject = None                 # {'why': 문자열, ...숫자}
        self._log_t = 0.0

    # ---- 잃음 판단 재료
    def note_accept(self, now):
        self.last_accept_t = now
        self.move_s = 0.0
        self.rej_first_t = self.rej_last_t = None

    def note_motion(self, now, v, w, dt):
        if self.start_t is None:
            self.start_t = now
        if abs(v) > 0.03 or abs(w) > 0.08:
            self.last_move_t = now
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
        self._why = {}
        hyps = []
        n_all = len({gi for gi, _, _ in obs})
        obs_all, obs = obs, [x for x in obs if self._class_sure(x[1], x[2])]
        n_obj = len({gi for gi, _, _ in obs})
        if n_all >= 2 and n_obj < 2:
            return None, None, ('global_class_unsure', {'objects': n_all, 'sure': n_obj})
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
                                    self._why[Q] = '%s %s+%s %s (방향 차 %.0f°·%.0f°)' % (
                                        ri.get('key') or ri['kind'], ca['kind'], rj.get('key') or rj['kind'], cb['kind'],
                                        *[math.degrees(abs(wrap(yaw_near(wrap(th + cd['yaw']), rg['yaw'], SYM[cd['kind']]) - rg['yaw'])))
                                          for cd, rg in ((ca, ri), (cb, rj))])
            if hyps:
                return self._pick(hyps, 'pair')
            if n_obj >= 2:
                why = ('global_pair_none', {'objects': n_obj})
                # 두 가구가 보이는데 맞는 짝 없음: 아래 한 가구로 넘어가지 않음 (가구 하나가 다른 물건일 수 있음)
                return None, None, why
        # 가구 하나 (11/26 20:32 실물: 식기함 앞 도킹 시작에서 식기함만 보여 12~19 cm 고칠 것을 'single_unverified' 로 계속 버리고
        #   map->odom 이 11~12 cm·1~2° 틀린 채 굳음). 잃음 상태이고 윤곽이 분명하고 (직각 두 변 / 두 끝이 진짜 끝인 한 변 / 다리 3+,
        #   종류는 길이 또는 반사 색으로 정해짐, 치수·변 길이 맞음) 지금 값에서 single_m·single_w 안 해가 딱 하나일 때만.
        #   대칭 (식기함 180°) 의 다른 해는 이 범위 밖이라 저절로 빠지고, 범위 밖 큰 고침은 두 가구 (위) 만 한다.
        if not lost:
            return None, None, ('global_single_not_lost', {})
        strong = [(gi, f, cd) for gi, f, cd in obs if self._strong(f, cd)]
        if not strong:
            return None, None, ('global_single_weak', {})
        P = compose(target, o)
        far = None
        for gi, f, cd in strong:
            for rg in self.furn:
                if rg['kind'] != cd['kind'] or not self._dims_ok(cd, rg):
                    continue
                sym = SYM[cd['kind']]
                for k in range(int(round(2 * math.pi / sym))):
                    th = wrap(rg['yaw'] + k * sym - cd['yaw'])
                    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
                    t = np.asarray(rg['center'], float) - R @ np.asarray(cd['center'], float)
                    dp, dw = math.hypot(float(t[0]) - P[0], float(t[1]) - P[1]), abs(wrap(th - P[2]))
                    if dp <= self.single_m and dw <= self.single_w:
                        hyps.append((1, float(cd.get('fit') or 0.0), (float(t[0]), float(t[1]), th)))
                    elif far is None or dp < far[0]:
                        far = (dp, math.degrees(dw))
        distinct = self._clusters(hyps)
        if not distinct:
            return None, None, ('global_single_far', {'dp_m': far[0] if far else -1.0, 'dw_deg': far[1] if far else -1.0,
                                                      'max_m': self.single_m, 'max_deg': math.degrees(self.single_w)})
        if len(distinct) != 1:
            return None, None, ('global_single_ambiguous', {'hyps': len(distinct)})
        return distinct[0][2], 'single', {'support': 1, 'res_m': distinct[0][1]}

    def _class_sure(self, f, cd):
        """종류 (식기함/식탁) 가 확실한가: 반사 색으로 정해짐, 또는 두 끝을 다 본 변 길이가 그 종류에만 맞음, 또는 다리.
        두 가구로 푼 해와 180° 뒤집힌 해는 '두 가구 종류를 맞바꾼' 짝일 뿐이고, 가운데 잔차 (두 점 정합이라 늘 거의 0)·
        방향 (식기함 180°·식탁 90° 대칭) 으로는 못 가린다. 그래서 종류가 확실한 가구만 전역 재위치에 쓴다."""
        kind = cd['kind']
        other = 'table' if kind == 'holder' else 'holder'
        if f['how'] == 'legs':
            return not f.get('check')
        refl = (f.get('sides') or {}).get('refl')
        if refl is not None and refl > 0:            # 반사가 다른 종류 색이면 안 됨 (검은 식기함 <= 17.5 < 회색 < 35 <= 흰 식탁)
            if (kind == 'holder' and refl >= 35.0) or (kind == 'table' and refl <= 17.5):
                return False
        if str(f.get('by') or '').startswith('refl'):
            return True
        (dk, tk), (do, to) = self.kdims[kind], self.kdims[other]
        sd = f.get('sides') or {}
        for key in ('a', 'b'):
            v = sd.get(key)
            if not v or not v[1]:
                continue
            L = float(v[0])
            if any(abs(L - d) <= tk for d in dk) and not any(abs(L - d) <= to + 0.015 for d in do):   # 0.015 = geom_detect AMB_EXTRA
                return True
        return False

    def _strong(self, f, cd):
        """가구 하나로 자세를 정할 만큼 윤곽이 분명한가."""
        fit_ok = float(cd.get('fit') or 0.0) <= self.single_fit
        if not self._class_sure(f, cd):
            return False
        known = cd.get('strict') or str(f.get('by') or '').startswith('refl')      # 길이 또는 반사 색으로 종류가 정해짐
        if f['how'] == 'legs':
            return int(f.get('n_legs') or 0) >= 3 and not f.get('check')
        if f['how'] == 'corner':                  # 직각 두 변 + 한 변 이상 두 끝이 진짜 끝
            return bool(known and fit_ok and (f['sides']['a'][1] or f['sides']['b'][1]))
        if f['how'] == 'side':                    # 두 끝이 진짜 끝인 한 변 (가운데는 안쪽으로 깊이 절반)
            return bool(known and fit_ok and f['sides']['a'][1])
        return False                              # side1 (끝 모르는 한 변)·end: 변 따라 위치를 못 정함

    def _clusters(self, hyps):
        out = []
        for h in sorted(hyps, key=lambda h: (-h[0], h[1])):
            if not any(math.hypot(h[2][0] - g[2][0], h[2][1] - g[2][1]) < 0.3 and abs(wrap(h[2][2] - g[2][2])) < math.radians(10)
                       for g in out):
                out.append(h)
        return out

    def _pick(self, hyps, kind):
        """가장 많은 가구가 맞고 잔차가 작은 해. 둘째 해가 같은 표 수면 잔차가 second_m 넘게 나빠야 받음."""
        cl = self._clusters(hyps)
        best = cl[0]
        b = 'best: 맞는 가구 %d, 잔차 %.3f m, %s' % (best[0], best[1], self._why.get(best[2], ''))
        if len(cl) > 1:
            sec = cl[1]
            d2 = (math.hypot(sec[2][0] - best[2][0], sec[2][1] - best[2][1]), math.degrees(wrap(sec[2][2] - best[2][2])))
            s2 = 'second: 맞는 가구 %d, 잔차 %.3f m, best 에서 %.2f m·%+.0f°, %s' % (sec[0], sec[1], d2[0], d2[1], self._why.get(sec[2], ''))
            if sec[0] >= best[0] and sec[1] < best[1] + self.second_m:
                return None, None, ('global_ambiguous', {'hyps': len(cl), 'best': b, 'second': s2})
        else:
            s2 = 'second: 없음'
        return best[2], kind, {'support': best[0], 'res_m': best[1], 'best': b, 'second': s2}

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
            big = abs(wrap(M[2] - target[2])) > self.big_w
            if big:
                # 크게 도는 해 (예: 180°): 멈춰 있을 때만 + 연속 n_big 장 (11/26 20:40 실물: 2.5 m·180° 틀림)
                need = max(need, self.n_big)
                if self.last_move_t is not None and now - self.last_move_t < 1.0:
                    need = 10 ** 6
                    ginfo = dict(ginfo, wait_big='움직이는 중이라 %.0f° 재위치 미룸' % math.degrees(abs(wrap(M[2] - target[2]))))
            if len(self.hist) >= need:
                Ms = [h[1] for h in self.hist[-need:]]
                glob = (float(np.mean([m[0] for m in Ms])), float(np.mean([m[1] for m in Ms])),
                        math.atan2(sum(math.sin(m[2]) for m in Ms), sum(math.cos(m[2]) for m in Ms)))
            else:
                ginfo = dict(ginfo, wait='%d/%s' % (len(self.hist), need if need < 10 ** 6 else '멈춤 기다림'))
        if glob is not None:
            dp, dw = math.hypot(glob[0] - target[0], glob[1] - target[1]), abs(wrap(glob[2] - target[2]))
            # map->odom 차이 = LIMO 자세 차이 (odom 이 같으므로). 추적 문 안이면 추적에 맡김 (튀지 않게)
            Pn, Pg = compose(target, o), compose(glob, o)
            dpr = math.hypot(Pn[0] - Pg[0], Pn[1] - Pg[1])
            if gk == 'pair' and (dpr > self.cor_m or dw > self.cor_w):
                self.hist = []
                return {'map_odom': glob, 'source': 'global', 'jump': True,
                        'log': '전역 재위치: 가구 두 개 이상 (%d 장 일치) LIMO (%.2f, %.2f, %.0f°) -> (%.2f, %.2f, %.0f°), %.2f m, %.0f° | %s | %s' % (
                            len(self.hist) if self.hist else need, Pn[0], Pn[1], math.degrees(Pn[2]),
                            Pg[0], Pg[1], math.degrees(Pg[2]), dpr, math.degrees(dw), ginfo.get('best', ''), ginfo.get('second', ''))}
        if tr is not None:
            return tr
        if glob is not None and gk == 'single':
            # 가구 하나: 범위 (single_m·single_w) 는 global_solve 가 이미 지킴. 튀지 않게 jump=False (_tick 이 초당 max_rate 로 다가감)
            self.hist = []
            Pn, Pg = compose(target, o), compose(glob, o)
            return {'map_odom': glob, 'source': 'furniture', 'jump': False,
                    'log': '가구 하나로 위치 고침 (잃음, 윤곽 %d 장 일치, 변 길이 차 %.3f m): %.3f m, %.1f°' % (
                        self.n_single, ginfo.get('res_m', 0.0), math.hypot(Pn[0] - Pg[0], Pn[1] - Pg[1]),
                        math.degrees(abs(wrap(Pg[2] - Pn[2]))))}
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
            self.core = LocCore(L, spec)             # 가구로 고치기·전역 재위치·잃음 판단 (ROS 없는 부분)
            self.confirm_t = 0.0                  # 마지막으로 위치가 확인된 (가구·사람·실행기가 고친) 벽시계 시각 -> 상태 파일
            self._odom_stamp = None
            self.odom = None                      # (x, y, yaw) odom->base_link
            self.odom_hist = []                   # [(시각, odom, |w|)] 최근 1 s
            self.scan = None
            self.target = self.cur = None         # map->odom (x, y, yaw)
            self.source, self.seq = 'none', 0
            self.runner = {'t': 0.0}
            self.last_corr_t = 0.0
            self.furn, self.furn_src = [], 'none'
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
            self.create_timer(1.0, self._pub_markers)
            self.create_subscription(Odometry, cfg['pose_topic'], self._on_odom, 20)
            self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._on_initialpose, 10)
            self.create_subscription(String, '/ts/localizer/correction', self._on_correction, 20)
            self.create_subscription(String, '/ts/localizer/furniture', self._on_furniture, latched)
            self.create_subscription(String, '/ts/nav2/self_mask', self._on_mask, 10)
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
            """예전 실행기(demo_runner)가 주행 중(또는 방금 자세를 고침)인가. 상태 표시용 (11/26 부터 고치기를 멈추지 않음)."""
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
            if source in ('furniture', 'global', 'initialpose', 'runner'):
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
            # 11/26: 예전엔 실행기(demo_runner)가 주행 중이면 (self_mask active·nav2_drive, 또는 5 s 안 /ts/localizer/correction)
            #   여기서 스스로 고치지 않았다. 실행기는 빠졌고 주문은 BT 가 돌린다 -> 주문 중에도 늘 가구로 고친다 (실행기가 다시 돌아
            #   /ts/localizer/correction 을 내도 그 값은 받고, 이 노드 고침도 계속: 둘 다 같은 등록 가구 기준)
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
            with self.lock:
                target = self.target
            res = self.core.update(now, target, o, det, self.furn)
            if res is None:
                return
            if res['log']:
                self.get_logger().info(res['log']) if res['source'] != 'global' else self.get_logger().warn(res['log'])
            self._set(res['map_odom'], res['source'], jump=res['jump'])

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
