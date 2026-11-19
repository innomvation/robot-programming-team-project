#!/usr/bin/env python3
"""11/19 실물 실패 장면 재현 (20261119_151842_live): 가는 길 앞에 사무용 의자 (다리 5개), 오른쪽은 비어 있음.

  python3 test_nav2_scene.py legacy          # 예전 지역 지도 길 고르기 (geo_drive)
  python3 test_nav2_scene.py nav2            # Nav2 (이 스크립트가 ts_localizer·ts_nav_bridge·nav2_demo.launch.py 를 use_sim_time:=true 로 같이 띄움)
  SCENE_OUT=결과.json  FAKE_SPEED=2 (시계 배속)

장면 (map 틀 = 출발 자리, x = 출발 방향):
- 출발 (0, 0, 0°), 목표 (2.0, 0, 0°).
- 사무용 의자: 가운데 (1.0, 0), 다리 5개 (반지름 0.30 m, 바퀴 반지름 2.5 cm, 바닥 위 0~10 cm) = 라이다 높이 아래라 라이다에 안 보이고
  깊이 카메라에만 보임. 가운데 기둥(반지름 2.5 cm, 15~45 cm)만 라이다에 보임. 가장 가까운 다리 끝이 몸 앞 약 0.55 m (실물 0.53 m).
- 왼쪽: 식탁 (65 x 61 cm, 가운데 (1.0, 0.85)) -> 의자 다리 끝과 식탁 사이 0.22 m 라 못 지나감. 오른쪽은 비어 있음.
- 가구 등록 없음 (실물처럼 식기함을 찾으러 가는 중).
판정: 목표 10 cm 안 도착 (Nav2 허용 6 cm + 가짜 odom 오차. 1 cm 줄 맞추기는 그 뒤 실행기 몫) + 몸(322 x 220)이 의자·식탁에 안 닿음.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault('FAKE_SPEED', '2')
import demo_runner as dr          # noqa: E402
import test_demo_fake as tdf      # noqa: E402  (dr.time 을 배속 시계로 바꿈)

CHAIR_C = np.array([1.0, 0.0])
GOAL = (2.0, 0.0, 0.0)
FLOOR_Z = -0.105


def chair_points(c, a0=math.pi / 2, d=0.006):
    """사무용 의자 표면 점 (세상 x, y, 바닥 위 높이). 다리 5개 + 바퀴 + 가운데 + 기둥 + 앉는 판."""
    P = []
    for k in range(5):
        a = a0 + k * 2 * math.pi / 5
        u, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        for s in np.arange(0.03, 0.30, d):              # 다리 (폭 4 cm, 바닥 위 6~10 cm)
            for wv in np.arange(-0.02, 0.0201, d):
                for h in np.arange(0.06, 0.1001, d):
                    q = c + u * s + n * wv
                    P.append((q[0], q[1], h))
        cc = c + u * 0.30                                # 바퀴 (반지름 2.5 cm, 바닥 위 0~6 cm)
        for t in np.arange(0, 2 * math.pi, d / 0.025):
            for h in np.arange(0.0, 0.0601, d):
                P.append((cc[0] + 0.025 * math.cos(t), cc[1] + 0.025 * math.sin(t), h))
    for r_, h0, h1 in ((0.04, 0.06, 0.15), (0.025, 0.15, 0.45)):   # 가운데·기둥
        for t in np.arange(0, 2 * math.pi, d / r_):
            for h in np.arange(h0, h1, d):
                P.append((c[0] + r_ * math.cos(t), c[1] + r_ * math.sin(t), h))
    for rr in np.arange(0.0, 0.23, 0.02):                # 앉는 판 (바닥 위 45 cm)
        for t in np.arange(0, 2 * math.pi, d / max(rr, 0.02)):
            P.append((c[0] + rr * math.cos(t), c[1] + rr * math.sin(t), 0.45))
    return np.asarray(P, float)


def render_depth(P, pose, cfg, K, shape=(480, 640)):
    """참 자세에서 본체 깊이 영상 (mm). 바닥은 지평선 아래 실제 거리, 위는 3 m 먼 벽 (기존 가짜 세상과 같음)."""
    from scipy.ndimage import minimum_filter
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    x0, y0, h0 = cfg['cam_xyz']
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = P[:, 0] - pose[0], P[:, 1] - pose[1]
    xb, yb, hb = c * dx + s * dy, -s * dx + c * dy, P[:, 2] + FLOOR_Z
    Z = xb - x0
    ok = Z > 0.12
    u = np.round(fx * (-(yb[ok] - y0)) / Z[ok] + cx).astype(int)
    v = np.round(fy * (-(hb[ok] - h0)) / Z[ok] + cy).astype(int)
    z = Z[ok]
    m = (u >= 0) & (u < shape[1]) & (v >= 0) & (v < shape[0])
    img = np.full(shape, np.inf)
    np.minimum.at(img, (v[m], u[m]), z[m])
    img = minimum_filter(img, size=7)
    vv = np.arange(shape[0], dtype=float)[:, None] - cy
    hc = h0 - FLOOR_Z
    bg = np.where(vv > 1.0, np.minimum(3.0, hc * fy / np.maximum(vv, 1e-6)), 3.0) * np.ones((1, shape[1]))
    out = np.minimum(img, bg)
    return np.round(out * 1000).astype(np.uint16)


def body_dist(pose, Q):
    """LIMO 몸 사각형(앞뒤 ±0.161, 옆 ±0.11)과 점들 사이 최소 거리 (안이면 음수)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = Q[:, 0] - pose[0], Q[:, 1] - pose[1]
    lx, ly = np.abs(c * dx + s * dy) - 0.161, np.abs(-s * dx + c * dy) - 0.11
    d = np.where((lx < 0) & (ly < 0), np.maximum(lx, ly), np.hypot(np.maximum(lx, 0), np.maximum(ly, 0)))
    return float(d.min())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('backend', choices=['legacy', 'nav2'])
    a = ap.parse_args()
    os.environ['TS_NAV_BACKEND'] = a.backend
    cfg, lcfg = dr.load_cfgs(argparse.Namespace(config=None))
    cfg.setdefault('nav', {})['server_wait_s'] = 90.0
    io = tdf.FakeIO(cfg, lcfg)
    W = io.W
    W['holder'] = (np.array([6.0, 6.0]), 0.0)          # 식기함·1번 식탁은 멀리 (장면에 안 끼게)
    W['table'] = (np.array([6.0, -6.0]), 0.0)
    W['table2'] = (np.array([1.0, 0.85]), 0.0)          # 왼쪽을 막는 식탁
    W['legs'] = [(CHAIR_C, 0.025)]                       # 라이다에는 기둥만
    W['people'] = []
    W['start'] = (0.0, 0.0, 0.0)
    io.true = (0.0, 0.0, 0.0)
    io.odom = dr.compose(io.true, (0.05, -0.03, math.radians(3.0)))
    dr.save_yaml(cfg['poses_path'], {'poses': {'home': [0.0, 0.0, 0.0]}})
    P = chair_points(CHAIR_C)
    K = [489.76, 0, 324.6, 0, 489.76, 210.8, 0, 0, 1]
    io.depth_frame = lambda: (render_depth(P, io.true, cfg, K), K)
    tc, ty = W['table2']
    tq = np.array(dr.rect_corners(tc, ty, tdf.TABLE_TRUE))
    tab = np.vstack([tq[i] + (tq[(i + 1) % 4] - tq[i]) * t for i in range(4) for t in np.linspace(0, 1, 40)])
    Q = np.vstack([P[P[:, 2] < 0.45][:, :2], tab])
    logdir = tempfile.mkdtemp(prefix='ts_nav2_scene_')
    nav = None
    side = []
    if a.backend == 'nav2':
        env = dict(os.environ)
        # 실물과 같은 구조: 위치 추정 노드·Nav2 다리를 Nav2 보다 먼저 (limo_jazzy.sh boot 순서). 가짜 세상 설정(임시 자리 기록 등)을 그대로 넘긴다
        cfg.setdefault('localizer', {})['state_path'] = os.path.join(logdir, 'localizer_state.yaml')
        cfg_path = os.path.join(logdir, 'cfg.yaml')
        dr.save_yaml(cfg_path, cfg)
        for nm in ('ts_localizer', 'ts_nav_bridge'):
            side.append(subprocess.Popen([sys.executable, '-u', os.path.join(HERE, '..', 'nav2', nm + '.py'), '--config', cfg_path,
                                          '--ros-args', '-p', 'use_sim_time:=true'],
                                         env=env, stdout=open(os.path.join(logdir, nm + '.log'), 'w'), stderr=subprocess.STDOUT,
                                         start_new_session=True))
        nav = subprocess.Popen(['ros2', 'launch', os.path.join(HERE, '..', 'nav2', 'nav2_demo.launch.py'), 'use_sim_time:=true'],
                               env=env, stdout=open(os.path.join(logdir, 'nav2.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    rn = dr.Runner(cfg, lcfg, io, True, logdir)
    rn.set_anchor('home')
    rn.grid = dr.OccGrid(float(cfg['geom'].get('grid_res_m', 0.05)), float(cfg['geom'].get('grid_size_m', 20.0)), (0.0, 0.0))
    rn.feed = io.make_feed(lcfg)
    trace, mind, at = [], [9.0], [None]
    run = [True]

    def watch():
        while run[0]:
            trace.append((round(io.true[0], 3), round(io.true[1], 3)))
            dd = body_dist(io.true, Q)
            if dd < mind[0]:
                mind[0] = dd
                at[0] = tuple(round(x, 3) for x in io.true)
            dr.time.sleep(0.1)
    threading.Thread(target=watch, daemon=True).start()
    dr.time.sleep(2.0)
    t0 = dr.time.time()
    ok, why = True, ''
    try:
        rn.geo_drive(GOAL, final_yaw=True)
    except dr.Abort as e:
        ok, why = False, str(e)
    T = dr.time.time() - t0
    run[0] = False
    err = math.hypot(io.true[0] - GOAL[0], io.true[1] - GOAL[1])
    ymin = min(y for _, y in trace) if trace else 0.0
    ymax = max(y for _, y in trace) if trace else 0.0
    res = {'backend': a.backend, 'geo_drive_ok': ok, 'why': why, 'arrived': ok and err < 0.10, 'goal_err_m': round(err, 3),
           'yaw_err_deg': round(math.degrees(dr.la.wrap(io.true[2] - GOAL[2])), 1), 'time_s': round(T, 1),
           'min_body_clear_m': round(mind[0], 3), 'min_clear_at': at[0], 'touched': mind[0] <= 0.0, 'y_range': [ymin, ymax], 'logdir': logdir}
    res['pass'] = bool(res['arrived'] and not res['touched'])
    print('[scene] ' + json.dumps(res, ensure_ascii=False), flush=True)
    out = os.environ.get('SCENE_OUT')
    if out:
        with open(out, 'w') as f:
            json.dump(dict(res, trace=trace[::5]), f, ensure_ascii=False)
    for sp in side:
        os.killpg(sp.pid, signal.SIGINT)
    if nav is not None:
        os.killpg(nav.pid, signal.SIGINT)
        try:
            nav.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(nav.pid, signal.SIGKILL)
    io.close()
    os._exit(0)


if __name__ == '__main__':
    main()
