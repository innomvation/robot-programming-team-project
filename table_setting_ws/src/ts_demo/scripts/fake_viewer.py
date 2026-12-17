#!/usr/bin/env python3
"""가짜 세상 화면 보기 (무한 반복): '고정 배치 1명 전체' 장면을 씨앗 1, 2, 3, ... 으로 계속 돌리며 위에서 본 그림으로 보여 준다.

  python3 fake_viewer.py [--speed 2] [--seed0 1] [--fps 10]
  끄기: 창 닫기 또는 kill $(cat ~/fake_viewer.pid)

장면 = 시험 (docs/setup/limo_demo_runner.md 11/22) 과 같음:
  FAKE_SCENE=layout FAKE_SEED=N python3 demo_runner.py run --fake   (식기함 앞 왼쪽 90°, 식탁 앞 오른쪽 더 멀리, ±0.3 m ±20°, 1명 4개)

구조: 판마다 자식 프로세스 (`--child`) 가 demo_runner.main() 을 그대로 돌리고 (실행기 동작은 안 바꿈), 옆 실 하나가
가짜 세상 (FakeIO) 과 실행기 (Runner) 상태를 읽기만 해서 0.1 s 마다 JSON 한 줄로 부모에게 보낸다. 부모는 matplotlib 으로 그린다.
판마다 새 프로세스라 test_demo_fake 의 모듈 전역 (씨앗·시계 배속) 이 깨끗하게 새로 잡힌다.
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
DEF_NAV = os.path.expanduser('~/rpt-aruco/table_setting_ws/src/ts_navigation/scripts')
ITEM_KO = {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'}
STEP_KO = {'holder': '식기함으로', 'pick': '집기', 'table': '식탁으로', 'place': '놓기', 'home': '출발 자리로'}


# ------------------------------------------------------------------ 자식: 실행기 돌리기 + 상태 읽기만
def child(seed, speed, fd):
    os.environ.update(FAKE_SCENE='layout', FAKE_SEED=str(seed), FAKE_SPEED=str(speed))
    os.environ.setdefault('TS_NAV_DIR', DEF_NAV)
    out_json = tempfile.mktemp(prefix='fake_viewer_%d_' % seed, suffix='.json')
    os.environ['FAKE_OUT'] = out_json
    os.chdir(HERE)
    sys.path.insert(0, HERE)
    pipe = os.fdopen(fd, 'w', buffering=1)
    plock = threading.Lock()

    def send(d):
        with plock:
            pipe.write(json.dumps(d, ensure_ascii=False, default=float) + '\n')

    import importlib.util
    spec = importlib.util.spec_from_file_location('demo_runner', os.path.join(HERE, 'demo_runner.py'))
    dr = importlib.util.module_from_spec(spec)
    sys.modules['demo_runner'] = dr
    spec.loader.exec_module(dr)          # __name__ = 'demo_runner' 이라 main() 은 아직 안 돎
    sys.modules['__main__'] = dr         # test_demo_fake 가 '__main__' 을 실행기로 보고 시계 배속을 거기에 건다 (run --fake 와 같게)
    import numpy as np
    import test_demo_fake as tf

    ios = []
    init0 = tf.FakeIO.__init__

    def init(self, *a, **k):             # 만든 FakeIO 를 기억만 (동작은 그대로)
        init0(self, *a, **k)
        ios.append(self)
    tf.FakeIO.__init__ = init
    rng = np.random.default_rng(12345)
    done = threading.Event()

    def rect(c, y, dims):
        return [[float(p[0]), float(p[1])] for p in dr.rect_corners(np.asarray(c, float), float(y), dims)]

    def snap():
        if not ios:
            return None
        io = ios[0]
        W = io.W
        now = tf.time.time()
        rn = io.runner
        d = {'type': 'snap', 'true': [float(v) for v in io.true],
             'holder': rect(W['holder'][0], W['holder'][1], tf.HOLDER_TRUE),
             'table': rect(W['table'][0], W['table'][1], tf.TABLE_TRUE),
             'legs': [[float(c[0]), float(c[1]), float(r)] for c, r in list(W.get('legs', [])) + tf.people_legs(W, now, io.true)],
             'cups': [[float(c[0]), float(c[1]), float(r)] for c, r in W.get('cups', [])]}
        r = np.asarray(tf.ray_scan(W, io.true, rng=rng, t=now))
        a = io.true[2] - math.radians(tf.FOV) + math.radians(tf.INC) * np.arange(len(r))
        o = dr.compose(io.true, (0.103, 0.0, 0.0))
        ok = np.isfinite(r) & (r > 0.05) & (r < 6.0)
        d['scan'] = np.round(np.stack([o[0] + r[ok] * np.cos(a[ok]), o[1] + r[ok] * np.sin(a[ok])], axis=1), 3).tolist()
        objs = []
        held = io.holding
        placed = {k.split('@')[0]: v for k, v in list(io.placed_true.items()) if isinstance(v, dict)}
        if held in placed:
            held = None
        for i, ob in list((io.hobjs or {}).items()):
            if ob.get('p') is None or ob['obj'] in placed or ob['obj'] == held or ob.get('state') == 'held':
                continue
            objs.append({'id': i, 'obj': ob['obj'], 'p': [float(ob['p'][0]), float(ob['p'][1])]})
        d['objs'] = objs
        d['held'] = held
        pl = []
        for it, v in placed.items():          # 놓인 자리 = 참 놓을 자리 + 기록된 오차 (가짜 세상 placed() 의 역)
            try:
                uv = io.cfg['items'][it]['uv']
                ideal = io.T_MID + uv[0] * io.T_R + uv[1] * io.T_IN
                p = ideal + v['err_u'] * io.T_R + v['err_v'] * io.T_IN
                pl.append({'obj': it, 'p': [float(p[0]), float(p[1])]})
            except Exception:  # noqa: BLE001
                pass
        d['placed'] = pl
        d['min_clear'] = float(io.min_clear)
        st = {}
        if io.statuses:
            try:
                st = json.loads(io.statuses[-1])
            except ValueError:
                st = {}
        d['status'] = {k: st.get(k) for k in ('state', 'step', 'item', 'message', 'done', 'failed', 'left')}
        sc = getattr(io, 'last_scene', None)
        if sc:
            try:
                s = json.loads(sc)
                d['reg'] = [rect((f['x'], f['y']), f['yaw'], (f['w'], f['h'])) + [f['kind']] for f in s.get('furniture', [])]
                d['est'] = [s['robot']['x'], s['robot']['y'], s['robot']['yaw']] if s.get('robot') else None
                d['goal'] = s.get('goal')
                d['path'] = s.get('path') or []
            except (ValueError, KeyError, TypeError):
                pass
        if rn is not None:
            d['log'] = getattr(rn, '_last_log', '') or ''
            d['t'] = now - rn.t0
        else:
            d['t'] = 0.0
        return d

    def loop():
        while not done.is_set():
            try:
                s = snap()
                if s:
                    send(s)
            except Exception as e:  # noqa: BLE001
                send({'type': 'warn', 'msg': 'snap: %r' % e})
            time.sleep(0.1)
    threading.Thread(target=loop, daemon=True).start()
    rc, err = None, ''
    sys.argv = ['demo_runner.py', 'run', '--fake']
    try:
        rc = dr.main()
    except BaseException as e:  # noqa: BLE001
        err = '%s: %s' % (type(e).__name__, e)
        traceback.print_exc()
    done.set()
    res = {'type': 'end', 'rc': rc, 'err': err, 'ok': False}
    try:
        with open(out_json) as f:
            j = json.load(f)
        res.update(ok=bool(j.get('ok')), items=[[x['item'], bool(x.get('ok'))] for x in j.get('items', [])],
                   total_s=j.get('total_s'), min_clear=j.get('min_clear'), abort=j.get('abort'))
        os.remove(out_json)
    except (OSError, ValueError):
        pass
    try:
        if ios:
            shutil.rmtree(os.path.dirname(ios[0].cfg['log_root']), ignore_errors=True)   # 판마다 임시 폴더 정리 (무한 반복)
    except Exception:  # noqa: BLE001
        pass
    s = None
    try:
        s = snap()
    except Exception:  # noqa: BLE001
        pass
    if s:
        send(s)
    send(res)
    pipe.close()
    os._exit(0)


# ------------------------------------------------------------------ 부모: 그리기 + 판 돌리기
class Episode:
    def __init__(self, seed, speed, logpath):
        self.seed, self.latest, self.end, self.warn = seed, None, None, ''
        self.t_wall = time.time()
        self.t_last = time.time()
        r, w = os.pipe()
        self.flog = open(logpath, 'w')
        self.p = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--child', str(seed), '--speed', str(speed), '--fd', str(w)],
                                  pass_fds=(w,), stdout=self.flog, stderr=subprocess.STDOUT, cwd=HERE)
        os.close(w)
        self.rf = os.fdopen(r, 'r')
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for ln in self.rf:
            try:
                d = json.loads(ln)
            except ValueError:
                continue
            self.t_last = time.time()
            if d.get('type') == 'snap':
                self.latest = d
            elif d.get('type') == 'end':
                self.end = d
            elif d.get('type') == 'warn':
                self.warn = d.get('msg', '')
        if self.end is None:
            self.end = {'type': 'end', 'ok': False, 'err': '자식 프로세스가 결과 없이 끝남 (rc %s)' % self.p.poll()}

    def kill(self):
        try:
            self.p.kill()
        except OSError:
            pass
        try:
            self.p.wait(3)
        except Exception:  # noqa: BLE001
            pass
        self.flog.close()


def viewer(args):
    import matplotlib
    matplotlib.use(args.backend)
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Polygon, Circle
    from matplotlib.lines import Line2D
    names = {f.name for f in font_manager.fontManager.ttflist}
    # 한글: Noto CJK .ttc 는 matplotlib 에 'JP' 이름 하나로만 잡히지만 한글 글자도 들어 있다
    for fn in ('Noto Sans CJK KR', 'Noto Serif CJK KR', 'Noto Sans CJK JP', 'Noto Serif CJK JP', 'NanumGothic'):
        if fn in names:
            plt.rcParams['font.family'] = fn
            break
    plt.rcParams['axes.unicode_minus'] = False

    def S(x, y):                      # 출발 틀 (x 앞, y 왼쪽) -> 화면 (앞 = 위)
        return -y, x

    def SP(pts):
        return [S(p[0], p[1]) for p in pts]

    fig = plt.figure('가짜 세상 - 고정 배치 1명 전체 (무한 반복)', figsize=(15, 9.2))
    ax = fig.add_axes([0.03, 0.05, 0.58, 0.9])
    tx = fig.add_axes([0.63, 0.05, 0.35, 0.9])
    tx.axis('off')
    ax.set_aspect('equal')
    ax.set_xlim(-2.5, 2.5)
    ax.set_ylim(-1.7, 3.8)
    ax.grid(True, color='#e3e3e3', lw=0.6)
    ax.set_xlabel('← 왼쪽 (y)          m          오른쪽 →')
    ax.set_ylabel('앞 (x) m')
    ax.plot([0], [0], marker='+', color='k', ms=12)
    ax.text(0.05, -0.12, '출발 자리 (home)', fontsize=8, color='#555')
    holder_p = ax.add_patch(Polygon([[0, 0]] * 4, closed=True, fc='#f6d7a7', ec='#b5761b', lw=2))
    table_p = ax.add_patch(Polygon([[0, 0]] * 4, closed=True, fc='#cfe3f7', ec='#2b6cb0', lw=2))
    holder_t = ax.text(0, 0, '식기함', ha='center', va='center', fontsize=10, color='#7a4a0c')
    table_t = ax.text(0, 0, '식탁', ha='center', va='center', fontsize=10, color='#1d4f86')
    reg_ps = [ax.add_patch(Polygon([[0, 0]] * 4, closed=True, fill=False, ec='#d6336c', lw=1.5, ls='--', visible=False)) for _ in range(4)]
    trail, = ax.plot([], [], '-', color='#2f9e44', lw=1.2, alpha=0.7)
    path_l, = ax.plot([], [], ':', color='#7048e8', lw=1.5)
    scan_s = ax.scatter([], [], s=4, c='#e03131', zorder=4)
    robot_p = ax.add_patch(Polygon([[0, 0]] * 4, closed=True, fc='#8ce99a', ec='#2b8a3e', lw=2, zorder=5))
    robot_h, = ax.plot([], [], '-', color='#2b8a3e', lw=2.5, zorder=6)
    est_p = ax.add_patch(Polygon([[0, 0]] * 4, closed=True, fill=False, ec='#495057', lw=1, ls='--', zorder=5))
    goal_l, = ax.plot([], [], marker=(3, 0, 0), color='#7048e8', ms=14, ls='', zorder=6)
    goal_h, = ax.plot([], [], '-', color='#7048e8', lw=2, zorder=6)
    held_t = ax.text(0, 0, '', fontsize=9, color='#2b8a3e', zorder=7, fontweight='bold')
    dyn = []                          # 판마다 다시 그리는 작은 것들 (물건·다리)
    ax.legend(handles=[Line2D([], [], color='#2b8a3e', lw=2, label='LIMO (참)'),
                       Line2D([], [], color='#495057', lw=1, ls='--', label='LIMO (실행기 추정)'),
                       Line2D([], [], color='#d6336c', lw=1.5, ls='--', label='실행기 등록 가구'),
                       Line2D([], [], color='#e03131', marker='.', ls='', label='라이다 (지금)'),
                       Line2D([], [], color='#7048e8', ls=':', marker=(3, 0, 0), label='계획 길 / 목표'),
                       Line2D([], [], color='#2f9e44', lw=1.2, label='지나온 길')],
              loc='lower left', fontsize=8, framealpha=0.85)
    info = tx.text(0.0, 1.0, '', va='top', ha='left', fontsize=11, family=plt.rcParams['font.family'], wrap=True)
    banner = ax.text(0.5, 0.5, '', transform=ax.transAxes, ha='center', va='center', fontsize=34, fontweight='bold', zorder=20,
                     bbox=dict(boxstyle='round', fc='white', alpha=0.9), visible=False)
    OBJ_C = {'plate': '#f08c00', 'cup': '#1971c2', 'spoon': '#868e96', 'chopsticks': '#5f3dc4'}

    def body(p, L=0.322, Wd=0.22):
        c, s = math.cos(p[2]), math.sin(p[2])
        pts = [(p[0] + c * dx - s * dy, p[1] + s * dx + c * dy) for dx, dy in ((L / 2, Wd / 2), (-L / 2, Wd / 2), (-L / 2, -Wd / 2), (L / 2, -Wd / 2))]
        return SP(pts)

    def center(r):
        return S(sum(p[0] for p in r) / 4, sum(p[1] for p in r) / 4)

    tally = {'ok': 0, 'fail': 0}
    history = []
    seed = args.seed0
    flog = open(os.path.expanduser('~/fake_viewer.log'), 'a', buffering=1)

    def say(m):
        flog.write('%s %s\n' % (time.strftime('%m-%d %H:%M:%S'), m))

    closed = {'v': False}
    fig.canvas.mpl_connect('close_event', lambda e: closed.update(v=True))
    plt.show(block=False)
    while not closed['v']:
        ep = Episode(seed, args.speed, os.path.expanduser('~/fake_viewer_episode.log'))
        say('판 시작: 씨앗 %d, 시계 %.1f 배' % (seed, args.speed))
        tr = []
        for a in dyn:
            a.remove()
        dyn.clear()
        last_static = None
        banner.set_visible(False)
        result_shown = None
        while not closed['v']:
            try:
                d = ep.latest
                if d:
                    if last_static is None:
                        holder_p.set_xy(SP(d['holder']))
                        table_p.set_xy(SP(d['table']))
                        holder_t.set_position(center(d['holder']))
                        table_t.set_position(center(d['table']))
                        for c in d['cups']:
                            dyn.append(ax.add_patch(Circle(S(c[0], c[1]), c[2], fc='white', ec='#adb5bd', lw=0.8, zorder=3)))
                        last_static = True
                    for a in [a for a in dyn if getattr(a, '_dyn', False)]:
                        a.remove()
                        dyn.remove(a)

                    def add(a):
                        a._dyn = True
                        dyn.append(a)
                    for c in d['legs']:
                        add(ax.add_patch(Circle(S(c[0], c[1]), max(c[2], 0.02), fc='#495057', ec='none', zorder=3)))
                    seen_at = {}
                    for ob in d['objs']:      # 가짜 세상은 물건을 한 자리에 겹쳐 둠 -> 이름만 아래로 쌓아 보임
                        q = S(*ob['p'])
                        k_ = seen_at.setdefault((round(q[0], 2), round(q[1], 2)), [0])
                        add(ax.add_patch(Circle(q, 0.035, fc=OBJ_C.get(ob['obj'], 'k'), ec='k', lw=0.6, zorder=7)))
                        add(ax.text(q[0] + 0.05, q[1] + 0.03 - 0.09 * k_[0], ITEM_KO.get(ob['obj'], ob['obj']), fontsize=8, zorder=7,
                                    color=OBJ_C.get(ob['obj'], 'k')))
                        k_[0] += 1
                    for ob in d['placed']:
                        q = S(*ob['p'])
                        add(ax.add_patch(Circle(q, 0.035, fc=OBJ_C.get(ob['obj'], 'k'), ec='#2b8a3e', lw=1.5, zorder=7)))
                        add(ax.text(q[0] + 0.04, q[1] - 0.06, ITEM_KO.get(ob['obj'], ob['obj']) + ' ✓', fontsize=8, color='#2b8a3e', zorder=7))
                    regs = d.get('reg') or []
                    for k, rp in enumerate(reg_ps):
                        if k < len(regs):
                            rp.set_xy(SP(regs[k][:4]))
                            rp.set_visible(True)
                        else:
                            rp.set_visible(False)
                    T = d['true']
                    if not tr or math.hypot(T[0] - tr[-1][0], T[1] - tr[-1][1]) > 0.01:
                        tr.append(T[:2])
                    trail.set_data(*zip(*SP(tr))) if tr else None
                    robot_p.set_xy(body(T))
                    h0, h1 = S(T[0], T[1]), S(T[0] + 0.25 * math.cos(T[2]), T[1] + 0.25 * math.sin(T[2]))
                    robot_h.set_data([h0[0], h1[0]], [h0[1], h1[1]])
                    if d.get('est'):
                        est_p.set_xy(body(d['est']))
                        est_p.set_visible(True)
                    else:
                        est_p.set_visible(False)
                    sc = d.get('scan') or []
                    scan_s.set_offsets(SP(sc) if sc else [[9, 9]])
                    pth = d.get('path') or []
                    path_l.set_data(*zip(*SP(pth))) if pth else path_l.set_data([], [])
                    g = d.get('goal')
                    if g:
                        gq = S(g['x'], g['y'])
                        gh = S(g['x'] + 0.2 * math.cos(g['yaw']), g['y'] + 0.2 * math.sin(g['yaw']))
                        goal_l.set_data([gq[0]], [gq[1]])
                        goal_h.set_data([gq[0], gh[0]], [gq[1], gh[1]])
                    else:
                        goal_l.set_data([], [])
                        goal_h.set_data([], [])
                    if d.get('held'):
                        held_t.set_text('쥔 것: %s' % ITEM_KO.get(d['held'], d['held']))
                        held_t.set_position((h0[0] + 0.2, h0[1] + 0.15))
                    else:
                        held_t.set_text('')
                st = (d or {}).get('status') or {}
                step = st.get('step') or ''
                lines = ['가짜 세상: 고정 배치 1명 전체 (무한 반복)', '',
                         '판 %d    씨앗 %d    시계 %.1f 배' % (len(history) + 1, seed, args.speed),
                         '가짜 세상 시간 %.0f s    (실제 %.0f s)' % ((d or {}).get('t', 0.0), time.time() - ep.t_wall),
                         '결과 누계: 성공 %d / 실패 %d' % (tally['ok'], tally['fail']), '',
                         '단계: %s %s' % (STEP_KO.get(step, step), ITEM_KO.get(st.get('item') or '', st.get('item') or '')),
                         '상태: %s' % (st.get('message') or ''),
                         '놓음: %s' % ', '.join(ITEM_KO.get(x, x) for x in (st.get('done') or [])),
                         '실패: %s' % ', '.join(ITEM_KO.get(x, x) for x in (st.get('failed') or [])),
                         '남음: %s' % ', '.join(ITEM_KO.get(x, x) for x in (st.get('left') or [])),
                         '쥔 것: %s' % ITEM_KO.get((d or {}).get('held') or '', '-'),
                         '몸-가구 최소 거리: %.1f cm' % (100 * (d or {}).get('min_clear', 9.0)) if d and d.get('min_clear', 9) < 5 else '몸-가구 최소 거리: -',
                         '', '실행기 마지막 로그:']
                lg = (d or {}).get('log') or ''
                lines += [lg[i:i + 44] for i in range(0, min(len(lg), 44 * 5), 44)] or ['']
                lines += ['', '지난 판:'] + ['  씨앗 %d: %s' % (s_, r_) for s_, r_ in history[-8:]]
                if ep.warn:
                    lines += ['', '(주의) ' + ep.warn[:60]]
                info.set_text('\n'.join(lines))
                if ep.end is not None and result_shown is None:
                    e = ep.end
                    ok = bool(e.get('ok'))
                    tally['ok' if ok else 'fail'] += 1
                    nok = sum(1 for _, o in e.get('items') or [] if o)
                    why = e.get('err') or (e.get('abort') or [''])[0] if not ok else ''
                    history.append((seed, ('성공 %d/4' % nok) if ok else ('실패 %d/4 %s' % (nok, (why or '')[:30]))))
                    say('판 끝: 씨앗 %d, %s, 가짜 세상 %.0f s, %s' % (seed, '성공' if ok else '실패', float(e.get('total_s') or 0), json.dumps(e, ensure_ascii=False)[:300]))
                    banner.set_text('성공 (씨앗 %d)' % seed if ok else '실패 (씨앗 %d)' % seed)
                    banner.set_color('#2b8a3e' if ok else '#c92a2a')
                    banner.set_visible(True)
                    result_shown = time.time()
                elif ep.end is None and ((time.time() - ep.t_last > 90) or ((d or {}).get('t', 0) > args.max_sim_s)):
                    ep.end = {'type': 'end', 'ok': False, 'err': '응답 없음/시간 초과'}
                    ep.kill()
                if result_shown is not None and time.time() - result_shown > args.hold_s:
                    break
                plt.pause(1.0 / args.fps)
            except Exception as e:  # noqa: BLE001  화면 쪽 오류도 멈추지 않고 다음으로
                say('화면 오류: %r\n%s' % (e, traceback.format_exc()))
                try:
                    plt.pause(0.5)
                except Exception:  # noqa: BLE001
                    time.sleep(0.5)
                if ep.end is not None and (result_shown is None or time.time() - result_shown > args.hold_s):
                    break
        ep.kill()
        seed += 1
    say('창 닫힘 -> 끝')


def main():
    ap = argparse.ArgumentParser(description='가짜 세상 화면 보기 (고정 배치 1명 전체, 무한 반복)')
    ap.add_argument('--speed', type=float, default=2.0, help='가짜 세상 시계 배속 (1 = 실제 속도)')
    ap.add_argument('--seed0', type=int, default=1, help='첫 씨앗 (판마다 +1)')
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--hold-s', type=float, default=2.0, help='판 끝 결과를 보여 주는 시간 (실제 s)')
    ap.add_argument('--max-sim-s', type=float, default=2400.0, help='한 판 가짜 세상 시간 한계 (넘으면 실패로 치고 다음 판)')
    ap.add_argument('--backend', default='TkAgg')
    ap.add_argument('--child', type=int, help=argparse.SUPPRESS)
    ap.add_argument('--fd', type=int, help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.child is not None:
        child(a.child, a.speed, a.fd)
        return
    viewer(a)


if __name__ == '__main__':
    main()
