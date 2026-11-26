#!/usr/bin/env python3
"""가짜 서버 + BT 를 띄워 시나리오별로 돌리고, 로그로 결과를 판정한다. test_safety.sh / test_replan.sh 가 부른다.

사용: bt_test_cases.py safety|replan|ppa [시나리오 이름 ...]
로그: $TS_TEST_DIR/<묶음>/<시나리오>/{bt.log, mock.log, runs/runs.jsonl}  (기본 /tmp/ts_bt_tests)
판정 근거는 네 가지다: BT 로그(say 줄), 가짜 서버의 MOTION 줄(동작 시작·취소요청·정지 시각), 가짜 서버가 받아 적은 /ts/say 문장(SAY 줄),
결과 기록 runs.jsonl 마지막 줄.
"""
import json
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
BASE = os.environ.get('TS_TEST_DIR', '/tmp/ts_bt_tests')
MOTION_KINDS = ('nav', 'dock', 'spin', 'align', 'find', 'pick', 'place', 'fold', 'carry')
ALL4 = 'plate,cup,spoon,chopsticks'


class Run:
    """시나리오 한 번의 결과 (로그를 읽어 둔 것)."""

    def __init__(self, d):
        self.dir = d
        self.bt_raw = open(os.path.join(d, 'bt.log'), encoding='utf-8', errors='replace').read()
        self.mock_raw = open(os.path.join(d, 'mock.log'), encoding='utf-8', errors='replace').read()
        # BT 줄: "[INFO] [1731.123] [space_bt_bridge]: 글" → (시각, 글)
        self.bt = [(float(m.group(1)), m.group(2)) for m in
                   re.finditer(r'^\[\w+\] \[([\d.]+)\] \[[^\]]+\]: (.*)$', self.bt_raw, re.M)]
        self.events = [(m.group(1), m.group(2), int(m.group(3)), float(m.group(4)), m.group(5)) for m in
                       re.finditer(r'MOTION (\S+) (\w+)#(\d+) t=([\d.]+) ?(.*)$', self.mock_raw, re.M)]
        self.says = [m.group(1) for m in re.finditer(r'SAY t=[\d.]+ (.*)$', self.mock_raw, re.M)]   # /ts/say 로 나온 문장 (순서대로)
        self.record = None
        p = os.path.join(d, 'runs', 'runs.jsonl')
        if os.path.exists(p):
            lines = [x for x in open(p, encoding='utf-8').read().splitlines() if x.strip()]
            self.record = json.loads(lines[-1]) if lines else None

    # --- BT 로그 ---
    def lines(self, pat):
        return [t for _, t in self.bt if re.search(pat, t)]

    def has(self, pat):
        return bool(self.lines(pat))

    def done_line(self):
        x = self.lines('MISSION_DONE')
        return x[-1] if x else ''

    # --- 가짜 서버 MOTION ---
    def starts(self, kind=None):
        return [e for e in self.events if e[0] == '시작' and (kind is None or e[1] == kind)]

    def intervals(self):
        """(종류, 번호, 시작, 정지 또는 inf, 취소요청 시각 또는 None)"""
        iv = {}
        for ev, kind, gid, t, _ in self.events:
            if ev == '시작':
                iv[gid] = [kind, gid, t, float('inf'), None]
            elif gid in iv and ev == '정지':
                iv[gid][3] = t
            elif gid in iv and ev == '취소요청':
                iv[gid][4] = t
        return sorted(iv.values(), key=lambda x: x[2])

    def overlaps(self):
        """동시에 움직인 동작 쌍 (없어야 한다)."""
        iv = self.intervals()
        bad = []
        for i, a in enumerate(iv):
            for b in iv[i + 1:]:
                if b[2] < a[3] and a[2] < b[3]:
                    bad.append((f'{a[0]}#{a[1]}', f'{b[0]}#{b[1]}'))
        return bad

    def items_of(self, kind):
        return [e[4].split()[0] for e in self.starts(kind) if e[4]]


def run_case(suite, name, env, table=1, seats=2, timeout=150, order_extra=(), later_orders=()):
    d = os.path.join(BASE, suite, name)
    os.makedirs(os.path.join(d, 'runs'), exist_ok=True)
    for f in ('bt.log', 'mock.log', 'runs/runs.jsonl'):
        if os.path.exists(os.path.join(d, f)):
            os.remove(os.path.join(d, f))
    e = dict(os.environ)
    e.update({'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '77'), 'MOCK_TIME': os.environ.get('MOCK_TIME', '0.15'),
              'TS_LOG_DIR': os.path.join(d, 'runs'), 'PYTHONUNBUFFERED': '1',
              'TS_FURNITURE': 'places'})   # 가구 지도·가구 찾기 서버 없이 places.yaml 서는 자리 (흉내 서버 시험)
    e.update({k: str(v) for k, v in env.items()})
    procs = []
    try:
        with open(os.path.join(d, 'mock.log'), 'w') as mf, open(os.path.join(d, 'bt.log'), 'w') as bf:
            mock = subprocess.Popen([sys.executable, '-u', os.path.join(HERE, 'mock_servers.py')], env=e,
                                    stdout=mf, stderr=subprocess.STDOUT)
            procs.append(mock)
            bt = subprocess.Popen(['bash', os.path.join(HERE, 'run_bt.sh')], env=e, stdout=bf, stderr=subprocess.STDOUT)
            procs.append(bt)
            time.sleep(3)
            subprocess.run([sys.executable, os.path.join(HERE, 'order.py'), str(table), str(seats), *order_extra], env=e,
                           check=True, stdout=subprocess.DEVNULL)
            for delay, text in later_orders:     # 주문 하는 중에 보내는 주문 (예: 홈 복귀 거절 시험)
                time.sleep(delay)
                subprocess.run([sys.executable, os.path.join(HERE, 'order.py'), *text.split()], env=e, stdout=subprocess.DEVNULL)
            t_end = time.monotonic() + timeout
            while time.monotonic() < t_end:
                txt = open(os.path.join(d, 'bt.log'), encoding='utf-8', errors='replace').read()
                if 'MISSION_DONE' in txt or bt.poll() is not None:
                    break
                time.sleep(0.5)
            time.sleep(1.0)      # 끝난 뒤 혹시 더 움직이는지 1초 더 본다
    finally:
        for p in procs:          # 이 시험이 띄운 프로세스만 PID 로 끈다
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
    return Run(d)


class Checker:
    def __init__(self):
        self.results = []    # (시나리오, 통과?, 실패한 항목들, 요약)

    def case(self, name, run, checks, summary=''):
        failed = [msg for ok, msg in checks if not ok]
        self.results.append((name, not failed, failed, summary))
        mark = '통과' if not failed else '실패'
        print(f'[{mark}] {name}  {summary}')
        for msg in failed:
            print(f'       ✗ {msg}')
        if failed:
            print(f'       로그: {run.dir}')
        sys.stdout.flush()

    def report(self):
        n_ok = sum(1 for r in self.results if r[1])
        print(f'\n결과: {n_ok}/{len(self.results)} 통과')
        return 0 if n_ok == len(self.results) else 1


def common(run):
    """모든 시나리오 공통: 주문이 끝났고, 두 동작이 동시에 움직인 적이 없다."""
    ov = run.overlaps()
    return [(bool(run.done_line()), 'MISSION_DONE 이 없음 (시간 안에 안 끝남)'),
            (not ov, f'동작이 겹침: {ov[:3]}'),
            (run.record is not None, 'runs.jsonl 기록 없음')]


# 스피커 안내 문장 (config.yaml speech 기본값, 1번 테이블 2자리 주문)
SAY_OK = '1번 테이블 2명 세팅 주문을 확인했습니다.'
SAY_START = '1번 테이블 세팅을 시작합니다.'
SAY_DONE = '1번 테이블 세팅을 완료했습니다.'
SAY_PERSON = '사람이 가까이에 있습니다. 잠시 멈추겠습니다.'


def voice(run, done):
    """/ts/say 확인: 주문 확인·시작은 한 번씩 이 순서로. 완료는 done 이면 맨 끝에 한 번, 아니면 0번."""
    s = run.says
    c = [(s.count(SAY_OK) == 1 and s.count(SAY_START) == 1, f'주문 확인·시작 안내가 한 번씩이 아님: {s}'),
         (SAY_OK in s and SAY_START in s and s.index(SAY_OK) < s.index(SAY_START), f'주문 확인 → 시작 순서가 아님: {s}')]
    if done:
        c.append((s.count(SAY_DONE) == 1 and s[-1] == SAY_DONE, f'완료 안내가 맨 끝에 한 번이 아님: {s}'))
    else:
        c.append((SAY_DONE not in s, f'다 못 했는데 완료라고 말함: {s}'))
    return c


def no_human(run):
    """사람 개입 없음 (11/19 팀장 결정): 도움 요청 0회, 사람에게 부탁하는 음성 문장 없음."""
    rec = run.record or {}
    asks = [x for x in run.says if re.search(r'주세요|도와', x)]
    return [(rec.get('helps') == [], f'도움 요청이 있음: {rec.get("helps")}'),
            (not asks, f'사람에게 부탁하는 음성 문장이 있음: {asks}')]


def locked_said(run):
    return any(x.startswith('안전을 위해 멈췄습니다.') for x in run.says)


def next_start_after(run, t, exclude_gid=None):
    later = [e for e in run.starts() if e[3] > t and e[2] != exclude_gid]
    return later[0] if later else None


def stop_then_next(run, kind):
    """취소된 kind 동작: (취소요청 시각, 정지 시각, 그 사이 시작한 다른 동작들, 정지 뒤 첫 동작)"""
    for k, gid, t0, t1, tc in run.intervals():
        if k == kind and tc is not None:
            between = [e for e in run.starts() if tc <= e[3] < t1 and e[2] != gid]
            return tc, t1, between, next_start_after(run, t1, gid)
    return None


# ================================================================ 정지 보장 (Part 1) =================================================

def suite_safety(ck, only):
    S = 'safety'
    fast = {'server_wait_s': 1.5}

    def want(n):
        return not only or n in only

    if want('1a_pick_slow_cancel'):
        # 집기가 스스로 안 끝나 시간 초과 → 취소 → 가짜 서버가 1.5 s 더 움직이다 멈춤 → 쥔 채 이동 자세(carry)
        # 11/19 팀장 결정(사람 개입 없음): 쥐었는지 모르면 쥔 것으로 보고 자리에서 놓기까지 이어 간다 (빈손이면 놓기 서버가 알려 줌)
        r = run_case(S, '1a_pick_slow_cancel', {'TS_ITEMS': 'cup', 'MOCK_HANG': 'pick:1', 'MOCK_SLOW_CANCEL': 'pick:10',
                                                 'TS_CFG': json.dumps(dict(fast, timeouts_s={'pick': 3}))})
        sc = stop_then_next(r, 'pick')
        ok = sc is not None
        c = common(r) + [
            (ok, '집기 취소 기록이 없음'),
            (ok and not sc[2], f'취소요청~정지 사이에 다른 동작이 시작됨: {sc and sc[2]}'),
            (ok and sc[1] - sc[0] > 1.0, '느린 취소가 흉내 내지지 않음 (정지가 너무 빠름)'),
            (ok and sc[3] is not None and sc[3][1] == 'carry', f'정지 뒤 첫 동작이 쥔 채 이동 자세(carry)가 아님: {sc and sc[3]}'),
            (r.has('PickObject 실패: 시간 초과 .*멈춤 확인됨'), '집기 실패 이유에 "멈춤 확인됨"이 없음'),
            (r.has('리플랜: .*쥐었는지 모름 → 쥔 것으로 보고'), '쥐었는지 모를 때 놓기로 이어 간다는 기록 없음'),
            (r.record and not r.record.get('abort') and r.record.get('done') == 2, f'멈추지 않고 2/2 끝나야 함: {r.done_line()}'),
            (r.has('이동: home'), '홈으로 안 감')] + no_human(r)
        ck.case('1a 집기 시간 초과 + 느린 취소', r, c,
                f'취소→정지 {sc[1] - sc[0]:.2f} s, 그 사이 다른 동작 {len(sc[2])}개, 다음 동작 {sc[3][1] if sc[3] else "-"}' if ok else '')

    if want('1b_find_slow_cancel'):
        # 찾기(팔 카메라 움직임)가 시간 초과 → 취소 1.5 s 지연 → 멈춘 뒤 팔 접기 → 다시 시도해서 끝까지
        r = run_case(S, '1b_find_slow_cancel', {'TS_ITEMS': 'cup', 'MOCK_HANG': 'find:1', 'MOCK_SLOW_CANCEL': 'find:10',
                                                 'TS_CFG': json.dumps(dict(fast, timeouts_s={'find': 1.5}))})
        sc = stop_then_next(r, 'find')
        ok = sc is not None
        c = common(r) + [
            (ok and not sc[2], f'취소요청~정지 사이에 다른 동작이 시작됨: {sc and sc[2]}'),
            (ok and sc[3] is not None and sc[3][1] == 'fold', f'정지 뒤 첫 동작이 팔 접기가 아님: {sc and sc[3]}'),
            (r.record and r.record['done'] == 2 and not r.record['abort'], f'2개 다 성공해야 함: {r.done_line()}'),
            (r.has('이동: home'), '홈으로 안 감')]
        ck.case('1b 찾기 시간 초과 + 느린 취소 → 이어서 끝까지', r, c,
                f'취소→정지 {sc[1] - sc[0]:.2f} s, 다음 동작 {sc[3][1] if sc[3] else "-"}, {r.done_line()[-60:]}' if ok else '')

    if want('2_slow_accept'):
        # goal 응답이 3 s 늦게 옴, 집기 시간 제한 1.5 s → 늦게 온 goal 은 바로 취소되어야 하고, 노드가 다시 running 이 되면 안 된다
        # (11/19) 집기마다 응답이 늦으므로 시도 1번·자리 1개로 본다 (쥐었는지 모르면 놓기로 이어 가는 규칙이 다시 집기를 부르지 않게)
        r = run_case(S, '2_slow_accept', {'TS_ITEMS': 'cup', 'MOCK_SLOW_ACCEPT': 'pick:20',
                                          'TS_CFG': json.dumps(dict(fast, timeouts_s={'pick': 1.5}, max_attempts=1, recheck_rounds=0))},
                     seats=1)
        iv = [x for x in r.intervals() if x[0] == 'pick']
        ok = bool(iv)
        c = common(r) + [
            (ok, '집기 서버가 goal 을 시작하지 않음'),
            (r.has('포기한 뒤에 goal 응답이 늦게 옴 → 바로 취소'), 'BT 가 늦은 응답을 바로 취소했다는 기록이 없음'),
            (ok and iv[0][4] is not None and iv[0][4] - iv[0][2] < 0.5, f'늦게 시작한 집기가 바로 취소되지 않음: {iv[:1]}'),
            (len(iv) == 1, f'집기를 또 보냄: {len(iv)}번'),
            (len(r.lines('^PickObject 실패:')) == 1 and r.has('^PickObject 실패: 시간 초과 .*멈춤 확인됨'),
             f'집기 실패 줄이 정확히 한 번(시간 초과, 멈춤 확인됨)이 아님: {r.lines("^PickObject 실패:")}'),
            (not r.has('집음:') and not r.has('PickObject 실패: 액션 상태'), '포기한 goal 의 결과를 해석함 (running 으로 되돌아감)'),
            (ok and (next_start_after(r, iv[0][3], iv[0][1]) or ('', 'carry'))[1] == 'carry', '집기 정지 뒤 첫 동작이 carry 가 아님')]
        ck.case('2 goal 응답 지연 (시간 제한보다 늦음)', r, c,
                f'시작→취소요청 {iv[0][4] - iv[0][2]:.2f} s, 집기 실패 줄 {len(r.lines("^PickObject 실패:"))}개' if ok and iv[0][4] else '')

    if want('3_ignore_cancel'):
        # 취소해도 서버가 끝내 멈췄다고 안 함 → 3 s 뒤 중단·잠금, 아무것도 더 움직이지 않음
        r = run_case(S, '3_ignore_cancel', {'TS_ITEMS': 'cup', 'MOCK_HANG': 'pick:1', 'MOCK_IGNORE_CANCEL': 'pick',
                                            'TS_CFG': json.dumps(dict(fast, timeouts_s={'pick': 1.5}, stop_confirm_timeout_s=3))})
        p = r.starts('pick')
        after = [e for e in r.starts() if p and e[3] > p[0][3]]
        rec = r.record or {}
        c = common(r) + [
            (bool(p), '집기 시작 없음'),
            (not after, f'멈춤 확인 없이 다른 동작을 보냄: {after}'),
            ('정지 확인 실패' in (rec.get('abort') or ''), f'중단 이유가 정지 확인 실패가 아님: {rec.get("abort")}'),
            (rec.get('abort_kind') == 'stuck' and rec.get('latch'), '잠금이 안 걸림'),
            (not r.has('이동: home'), '홈으로 감'),
            (locked_said(r), f'안전 잠금 안내가 없음: {r.says}')] + voice(r, False) + no_human(r)
        ck.case('3 취소 확인이 끝내 안 옴', r, c, f'중단: {rec.get("abort")}, 이후 동작 {len(after)}개')

    for mode, label in (('missing', '서버 없음'), ('fail', '실패 응답'), ('slow', '시간 초과')):
        n = f'{4 + ["missing", "fail", "slow"].index(mode)}_arm_{mode}'
        if not want(n):
            continue
        # 빈손 집기 실패(확률 1) → 팔 접기 호출 → 팔 서비스가 없음/실패/느림 → 중단, 다시 시도·다음 작업·홈 주행 없음
        r = run_case(S, n, {'TS_ITEMS': 'cup', 'MOCK_ARM': mode, 'MOCK_FAIL': 'pick:1.0',
                            'TS_CFG': json.dumps(dict(fast, timeouts_s={'fold': 2, 'carry': 2}))})
        rec = r.record or {}
        tasks = rec.get('tasks', [])
        fold = r.starts('fold')
        after_fold = [e for e in r.starts() if fold and e[3] > fold[0][3]]
        c = common(r) + [
            ('팔 정리 실패' in (rec.get('abort') or '') and {'missing': '없음', 'fail': '실패 응답', 'slow': '시간 초과'}[mode]
             in (rec.get('abort') or ''),
             f'중단 이유가 "팔 정리 실패({label})"가 아님: {rec.get("abort")}'),
            (rec.get('arm_state') == 'unknown', '팔 상태가 unknown 으로 안 남음'),
            (len(r.starts('pick')) == 1 and tasks and tasks[0]['attempts'] == 1, f'다시 시도함: 집기 {len(r.starts("pick"))}번'),
            (len(tasks) == 1 and tasks[0]['result'] == 'abort', f'다음 작업으로 넘어감: {tasks}'),
            (len(r.starts('nav')) == 1 and not r.has('이동: home'), f'주행함: nav {len(r.starts("nav"))}번'),
            (mode == 'missing' or not after_fold, f'팔 정리 뒤 다른 동작: {after_fold}'),
            (locked_said(r), f'안전 잠금 안내가 없음: {r.says}')] + voice(r, False) + no_human(r)
        ck.case(f'{n[0]} 팔 정리 {label}', r, c, f'중단: {rec.get("abort")}, nav {len(r.starts("nav"))}번, 집기 {len(r.starts("pick"))}번')

    if want('7a_plain'):
        r = run_case(S, '7a_plain', {'TS_ITEMS': ALL4})
        rec = r.record or {}
        c = common(r) + [(rec.get('done') == 8 and rec.get('complete'), f'8/8 아님: {r.done_line()}'),
                         (r.has('이동: home'), '홈으로 안 감')] + voice(r, True)
        ck.case('7a 회귀: 실패 없음 2자리 × 4종 (안내: 확인·시작·완료 한 번씩)', r, c, r.done_line()[-70:])

    if want('7b_fail_mix'):
        r = run_case(S, '7b_fail_mix', {'TS_ITEMS': ALL4, 'MOCK_SEED': 3, 'MOCK_FAIL': 'pick:0.3,place_drop:0.2,find:0.2'},
                     timeout=240)
        rec = r.record or {}
        c = common(r) + [(not rec.get('abort'), f'중단됨: {rec.get("abort")}'),
                         (rec.get('done', 0) >= 6, f'성공이 너무 적음: {r.done_line()}'),
                         (r.has('이동: home'), '홈으로 안 감')]
        ck.case('7b 회귀: 실패 섞기 (SEED 3)', r, c, r.done_line()[-90:])

    if want('8_voice'):
        # 스피커 안내: 사람 가까이 신호가 두 번 켜짐(켜진 동안 0.2 초마다 true) → 진입 때만 한 번씩, 모두 2번.
        # 말만 하고 작업은 그대로 끝까지 (정지는 주행 제어 몫이라 BT 는 멈추지 않는다)
        r = run_case(S, '8_voice', {'TS_ITEMS': 'cup', 'MOCK_PERSON': '5:2,9:2',
                                    'TS_CFG': json.dumps({'person_near_topic': '/ts/person_near'})})
        rec = r.record or {}
        c = common(r) + voice(r, True) + [
            (r.says.count(SAY_PERSON) == 2, f'사람 가까이 안내가 2번(진입 때만)이 아님: {r.says.count(SAY_PERSON)}번'),
            (rec.get('done') == 2 and rec.get('complete'), f'2/2 아님: {r.done_line()}')]
        ck.case('8 스피커 안내: 확인·시작·완료 한 번씩, 사람 가까이 진입 때만', r, c, f'/ts/say {len(r.says)}개: {r.says}')


# ================================================================ 리플랜 (Part 2) ===================================================

PRIO = {it: i for i, it in enumerate(ALL4.split(','))}


def succ(rec):
    return [t for t in (rec or {}).get('tasks', []) if t['result'] == 'success']


def task(rec, item, seat, result=None):
    for t in (rec or {}).get('tasks', []):
        if t['item'] == item and t['seat'] == seat and (result is None or t['result'] == result):
            return t
    return None


def suite_replan(ck, only):
    S = 'replan'

    def want(n):
        return not only or n in only

    if want('1_baseline'):
        r = run_case(S, '1_baseline', {'TS_ITEMS': ALL4})
        rec = r.record or {}
        c = common(r) + [(rec.get('done') == 8 and rec.get('complete'), f'8/8 아님: {r.done_line()}'),
                         (rec.get('replans') == [] and '리플랜 0회' in r.done_line(), f'리플랜이 생김: {rec.get("replans")}')]
        ck.case('1 기준: 실패 없음 → 8/8, 리플랜 0회', r, c, r.done_line()[-60:])

    if want('2_bad_pose'):
        env = {'TS_ITEMS': 'plate,cup', 'MOCK_BAD_POSE': 'holder_s2:1', 'TS_CFG': json.dumps({'recheck_rounds': 0, 'item_spot': {'plate': 'holder_s2'}})}
        a = run_case(S, '2a_bad_pose_replan', env)
        b = run_case(S, '2b_bad_pose_no_replan', dict(env, TS_REPLAN=0))
        ta, tb = task(a.record, 'plate', 'table1_seat1'), task(b.record, 'plate', 'table1_seat1')
        c = common(a) + common(b) + [
            (ta and ta['result'] == 'success' and ta['attempts'] == 2 and ta['strategies'] == ['normal', 'reapproach'],
             f'켬: 2번째 시도에 reapproach 로 성공해야 함: {ta}'),
            (sum(e[4] == 'holder_s2' for e in a.starts('dock')) >= 2, '켬: 앞으로 빠졌다가 다시 도킹하지 않음'),
            ((a.record or {}).get('done') == 4, f'켬: 4/4 아님: {a.done_line()}'),
            (tb and tb['result'] == 'giveup' and tb['attempts'] == 3 and set(tb['strategies']) == {'normal'},
             f'끔: 같은 방법 3번 뒤 포기해야 함: {tb}'),
            ((b.record or {}).get('done', 0) < 4, f'끔: 실패가 없음 (A/B 차이 없음): {b.done_line()}')]
        ck.case('2 나쁜 정차 자세 A/B (켬 → reapproach 성공 / 끔 → 실패)', a, c,
                f'켬 {a.done_line()[17:40]} {ta and ta["strategies"]} | 끔 {b.done_line()[17:40]} {tb and tb["strategies"]}')

    if want('3_bad_candidate'):
        r = run_case(S, '3_bad_candidate', {'TS_ITEMS': 'cup', 'MOCK_BAD_CANDIDATE': 'cup:0'})
        rec = r.record or {}
        t1, t2 = task(rec, 'cup', 'table1_seat1'), task(rec, 'cup', 'table1_seat2')
        c = common(r) + [
            (t1 and t1['result'] == 'success' and t1['strategies'] == ['normal', 'reapproach', 'next_candidate'],
             f'1번 컵: normal → reapproach → next_candidate 로 성공해야 함: {t1}'),
            (rec.get('supply', {}).get('cup', {}).get('bad_candidates') == [0], f'안 되는 후보 기록: {rec.get("supply", {}).get("cup")}'),
            (t2 and t2['result'] == 'success' and t2['attempts'] == 1, f'2번 컵은 처음부터 후보 1번으로 한 번에: {t2}'),
            (rec.get('done') == 2, f'2/2 아님: {r.done_line()}')]
        ck.case('3 안 되는 후보 → next_candidate', r, c, f'{t1 and t1["strategies"]}, 2번째 컵 시도 {t2 and t2["attempts"]}번')

    if want('4_empty'):
        r = run_case(S, '4_empty', {'TS_ITEMS': ALL4, 'MOCK_EMPTY': 'spoon'})
        rec = r.record or {}
        spoon_find = [i for i in r.items_of('find') if i == 'spoon']
        spoon_pick = [i for i in r.items_of('pick') if i == 'spoon']
        order = [(t['item'], t['result']) for t in rec.get('tasks', [])]
        first_spoon_giveup = next((i for i, x in enumerate(order) if x == ('spoon', 'giveup')), 99)
        last_chop = max([i for i, x in enumerate(order) if x == ('chopsticks', 'success')] or [99])
        c = common(r) + [
            (rec.get('done') == 6 and all(f['item'] == 'spoon' for f in rec.get('failed', [])) and len(rec.get('failed', [])) == 2,
             f'숟가락 2개만 빼고 6개 성공해야 함: {r.done_line()}'),
            (len(r.lines('리플랜: 숟가락 없음 .*비었음으로 보고')) == 1, '비었다는 판단 기록이 정확히 한 번이 아님'),
            ('1번 테이블, 8개 중 6개를 놓았습니다.' in r.says, f'결과 안내 없음: {r.says}'),
            (len(spoon_find) <= 3 and not spoon_pick, f'숟가락에 시도를 너무 많이 씀: 찾기 {len(spoon_find)}번, 집기 {len(spoon_pick)}번'),
            (last_chop < first_spoon_giveup, f'젓가락을 먼저 하지 않음 (미루기 안 됨): {order}'),
            (r.has('이동: home'), '홈으로 안 감')] + voice(r, False) + no_human(r)
        ck.case('4 식기함에 숟가락 없음 → 미룸·한 번 확인·포기', r, c,
                f'{r.done_line()[17:40]}, 숟가락 찾기 {len(spoon_find)}번·집기 {len(spoon_pick)}번')

    if want('5_refill'):
        r = run_case(S, '5_refill', {'TS_ITEMS': ALL4, 'MOCK_EMPTY': 'spoon', 'MOCK_REFILL': 'spoon:40'})
        rec = r.record or {}
        c = common(r) + [
            (rec.get('done') == 8 and not rec.get('failed'), f'8/8 아님: {r.done_line()}'),
            (len(r.lines('리플랜: 숟가락 없음 .*비었음으로 보고')) == 1, '비었다는 판단 기록이 한 번이 아님'),
            (r.has('리플랜: 숟가락 다시 보임'), '채워진 뒤 보통대로 돌아갔다는 기록이 없음')] + no_human(r)
        ck.case('5 비었다가 채워짐 → 8/8', r, c, r.done_line()[17:80])

    if want('6_blocked_seat'):
        # (11/19) 자리 서기 Fallback 이 한 번에 Nav2 를 4번까지 해 보므로 (출발점 / 물러나 다시 / 위치 다시 맞춘 뒤 / 기다렸다 다시)
        # "막힘"이 되려면 4번 넘게 막혀야 한다. 기다림은 시험이라 짧게
        r = run_case(S, '6_blocked_seat', {'TS_ITEMS': ALL4, 'MOCK_BLOCK': 'table1_seat1:4', 'TS_CFG': json.dumps({'block_wait_s': 0.5})})
        rec = r.record or {}
        s = succ(rec)
        seats = [t['seat'] for t in s]
        first_s1 = seats.index('table1_seat1') if 'table1_seat1' in seats else 99
        c = common(r) + [
            (rec.get('done') == 8, f'8/8 아님: {r.done_line()}'),
            (seats[:4] == ['table1_seat2'] * 4 and first_s1 == 4, f'다른 자리를 먼저 다 하고 막힌 자리를 나중에 해야 함: {seats}'),
            (rec.get('seat_state', {}).get('table1_seat1', {}).get('blocked'), '막힌 자리 기록 없음'),
            (any(x['rule'] == 'R-seat' and '대신' in x['text'] for x in rec.get('replans', [])), '든 접시를 다른 자리로 넘긴 기록 없음')]
        ck.case('6 막힌 자리 → 다른 자리 먼저, 나중에 완료', r, c, f'성공 순서 {[x[-1] for x in seats]}')

    if want('7_seat_first'):
        r = run_case(S, '7_seat_first', {'TS_ITEMS': ALL4, 'TS_CFG': json.dumps({'replan': {'order': 'seat_first'}})})
        rec = r.record or {}
        got = [(t['seat'][-1], t['item']) for t in succ(rec)]
        want_ = [(s, it) for s in '12' for it in ALL4.split(',')]
        c = common(r) + [(got == want_, f'seat_first 순서가 아님: {got}'), (rec.get('order_mode') == 'seat_first', '기록에 순서 방식 없음')]
        ck.case('7 seat_first 순서', r, c, ' '.join(f'{s}:{i[:2]}' for s, i in got))

    if want('8_budget'):
        r = run_case(S, '8_budget', {'TS_ITEMS': ALL4, 'TS_CFG': json.dumps({'replan': {'time_budget_s': 14, 'home_reserve_s': 0, 'order': 'item_first'}})})
        rec = r.record or {}
        dropped = rec.get('dropped', [])
        done_p = [PRIO[t['item']] for t in succ(rec)]
        c = common(r) + [
            (bool(dropped), '뺀 작업이 없음'),
            (not rec.get('failed'), f'뺀 작업이 실패로 기록됨: {rec.get("failed")}'),
            (dropped and done_p and min(PRIO[d['item']] for d in dropped) >= max(done_p), '우선순위 높은 것을 뺌'),
            ('뺀 작업' in r.done_line() and any('개를 놓았습니다' in x for x in r.says), f'뺀 작업 결과 안내 없음: {r.says}'),
            (r.has('이동: home'), '홈으로 안 감'),
            (rec.get('done', 0) + len(dropped) == 8, f'성공+뺀 것이 8이 아님: {rec.get("done")}+{len(dropped)}')]
        ck.case('8 시간 예산 14 s → 낮은 우선순위부터 뺌, 홈 복귀', r, c,
                f'성공 {rec.get("done")}개, 뺀 것 {[d["item"][:2] + d["seat"][-1] for d in dropped]}')

    if want('9a_fail_mix'):
        r = run_case(S, '9a_fail_mix', {'TS_ITEMS': ALL4, 'MOCK_SEED': 3, 'MOCK_FAIL': 'pick:0.3,place_drop:0.2,find:0.2'},
                     timeout=300)
        rec = r.record or {}
        c = common(r) + [(not rec.get('abort'), f'중단됨: {rec.get("abort")}'), (rec.get('done', 0) >= 6, f'성공이 적음: {r.done_line()}'),
                         (r.has('이동: home'), '홈으로 안 감')]
        ck.case('9a 회귀: 실패 섞기 (SEED 3)', r, c, r.done_line()[17:90])

    if want('9b_pick_hold'):
        # (11/19 팀장 결정: 사람 개입 없음) 쥐었지만 이동 자세까지 못 감 → 쥔 채 이동 자세(carry) → 새로 집지 않고 그대로 자리로 가서 놓음
        r = run_case(S, '9b_pick_hold', {'TS_ITEMS': 'cup', 'MOCK_FAIL': 'pick_hold:1.0'})
        rec = r.record or {}
        sc = [e for e in r.events if e[0] == '시작' and e[1] in ('pick', 'carry', 'place')]
        c = common(r) + [(not rec.get('abort'), f'중단됨: {rec.get("abort")}'),
                         (rec.get('done') == 2, f'2/2 아님: {r.done_line()}'),
                         (len(r.starts('pick')) == 2, f'자리마다 한 번씩만 집어야 함: {len(r.starts("pick"))}번'),
                         ([e[1] for e in sc][:3] == ['pick', 'carry', 'place'], f'집기 실패 뒤 carry → 놓기 순서가 아님: {[e[1] for e in sc]}'),
                         (r.has('이동: home'), '홈으로 안 감')] + no_human(r)
        ck.case('9b 쥔 채 집기 실패 → 쥔 채 이동 자세 → 그대로 놓기 (사람 호출 없음)', r, c, r.done_line()[17:60])


# ================================================================ PPA 재설계 (11/19) =================================================

def branches(run):
    """가지 로그 ("가지[이름] A 실패 → B")와 작업 결과 로그 — 어느 가지가 실행됐는지 보여 준다."""
    return [t for t in run.lines(r'^(가지\[|작업 결과:)')]


def suite_ppa(ck, only):
    S = 'ppa'

    def want(n):
        return not only or n in only

    def show(r):
        for b in branches(r):
            print(f'       · {b}')

    if want('p1_nav_stall'):
        # 식기함 대기 자리로 가는 Nav2 가 제자리걸음 → nav_progress_s 뒤 취소 → 다음 방법 "위치 다시 맞추고 다시" (11/25 도킹 트리)
        r = run_case(S, 'p1_nav_stall', {'TS_ITEMS': 'cup', 'MOCK_NAV_STALL': 'holder_s1:1', 'TS_CFG': json.dumps({'nav_progress_s': 1.0})})
        rec = r.record or {}
        sc = stop_then_next(r, 'nav')
        c = common(r) + [
            (r.has(r'GoTo\[holder_stage\] 실패: 제자리걸음'), 'Nav2 제자리걸음 실패 로그가 없음'),
            (sc is not None and not sc[2], f'제자리걸음 취소~정지 사이에 다른 동작: {sc and sc[2]}'),
            (r.has(r'가지\[식기함 옆에 서기 방법\] 빠지기 → 대기 자리 → 도킹 실패 → 위치 다시 맞추고 다시'), '다음 방법(위치 다시 맞추고 다시) 가지 로그 없음'),
            (bool(r.starts('reloc')), '위치 다시 맞추기 서비스를 안 부름'),
            (rec.get('done') == 2 and rec.get('complete'), f'2/2 아님: {r.done_line()}')] + voice(r, True)
        ck.case('P1 Nav2 제자리걸음 시간 초과 → 다음 방법 (위치 다시 맞추고 다시)', r, c, r.done_line()[17:60])
        show(r)

    if want('p2_park_retry'):
        r = run_case(S, 'p2_park_retry', {'TS_ITEMS': 'cup', 'MOCK_PARK_FAIL': 'holder_s1:1'})
        rec = r.record or {}
        c = common(r) + [
            (r.has(r'Dock\[holder\] 실패: 도킹 실패'), '도킹 실패 로그 없음'),
            (r.has(r'가지\[식기함 옆에 서기 방법\] 빠지기 → 대기 자리 → 도킹 실패 → 위치 다시 맞추고 다시'), '다음 방법(위치 다시 맞추고 다시) 가지 로그 없음'),
            (not rec.get('helps'), f'도움 요청이 생김: {rec.get("helps")}'),
            (rec.get('done') == 2 and rec.get('complete'), f'2/2 아님: {r.done_line()}')]
        ck.case('P2 도킹 실패 → 위치 다시 맞추고 다시 도킹 → 성공', r, c, r.done_line()[17:60])
        show(r)

    if want('p3a_park_defer'):
        # 식기함 도킹이 한동안 계속 실패 → 위치 다시 맞추고 다시 → 기다렸다 다시 → 모두 실패 (StationFailed)
        # → 시도가 남았으므로 처음부터 다시 서기 (2/3) → 성공 (11/26 실물: 도킹 한 번의 StationFailed 로 1/3 에서 포기했음)
        r = run_case(S, 'p3a_park_defer', {'TS_ITEMS': 'cup', 'MOCK_PARK_FAIL': 'holder_s1:3',
                                           'TS_CFG': json.dumps({'block_wait_s': 0.5})})
        rec = r.record or {}
        seats = [t['seat'] for t in succ(rec)]
        c = common(r) + [
            (r.has(r'가지\[식기함 옆에 서기 방법\] 빠지기 → 대기 자리 → 도킹 실패 → 위치 다시 맞추고 다시'), '위치 다시 맞추기 가지 로그 없음'),
            (r.has(r'가지\[식기함 옆에 서기 방법\] 위치 다시 맞추고 다시 실패 → 기다렸다 다시'), '기다렸다 다시 가지 로그 없음'),
            (r.has(r'작업 결과: cup@table1_seat1 → retry'), '다시 시도 결정 로그 없음 (StationFailed 뒤 2/3)'),
            (not r.has(r'작업 포기: cup@table1_seat1'), '포기함'),
            (bool(r.starts('reloc')), '위치 다시 맞추기 서비스를 안 부름'),
            (seats == ['table1_seat1', 'table1_seat2'], f'다시 서서 순서대로 해야 함: {seats}'),
            (rec.get('done') == 2 and rec.get('complete'), f'2/2 아님: {r.done_line()}')] + voice(r, True) + no_human(r)
        ck.case('P3a 도킹이 모든 방법에서 실패 → 처음부터 다시 서기 (2/3) → 성공', r, c, f'성공 순서 {[x[-1] for x in seats]}')
        show(r)

    if want('p3b_park_giveup'):
        # 컵 자리(holder_s1, 접시는 이 시험만 holder_s2) 주차가 끝까지 안 됨 → 컵 작업은 미뤘다가 한 번 더 → 또 안 되면 포기 기록, 접시는 계속 (사람 개입 없음)
        r = run_case(S, 'p3b_park_giveup', {'TS_ITEMS': 'plate,cup', 'MOCK_PARK_FAIL': 'holder_s1:999',
                                            'TS_CFG': json.dumps({'block_wait_s': 0.3, 'recheck_rounds': 0, 'item_spot': {'plate': 'holder_s2'}})}, timeout=240)
        rec = r.record or {}
        gave = {(g['item'], g['seat']) for g in rec.get('given_up', [])}
        c = common(r) + [
            (rec.get('done') == 2 and all(t['item'] == 'plate' for t in succ(rec)), f'접시 2개는 놓아야 함: {r.done_line()}'),
            (gave == {('cup', 'table1_seat1'), ('cup', 'table1_seat2')}, f'컵 2개 포기 기록이 아님: {rec.get("given_up")}'),
            (len(rec.get('deferred', [])) == 2, f'컵마다 한 번씩 미뤄야 함: {rec.get("deferred")}'),
            (all(i != 'cup' for i in r.items_of('find')), '주차를 못 했는데 컵을 찾음'),
            (not rec.get('abort') and not rec.get('latch'), f'중단·잠금됨: {rec.get("abort")}'),
            (r.has('이동: home'), '홈으로 안 감'),
            ('1번 테이블, 4개 중 2개를 놓았습니다.' in r.says, f'결과 안내 없음: {r.says}')] + voice(r, False) + no_human(r)
        ck.case('P3b 주차가 끝까지 안 됨 → 미룸 → 한 번 더 → 포기 기록 후 계속', r, c, r.done_line()[17:60])
        show(r)

    if want('p4_drop'):
        # 쥔 컵을 자리로 가다 떨어뜨림 → Holding 실패 → 하던 이동 취소 → 다시 집기 (다시 계획하지 않음)
        r = run_case(S, 'p4_drop', {'TS_ITEMS': 'cup', 'MOCK_DROP': 'cup:1',
                                    'TS_CFG': json.dumps({'holding_topic': '/ts/gripper_holding', 'drop_confirm_s': 0.1})})
        rec = r.record or {}
        t1 = task(rec, 'cup', 'table1_seat1')
        navs = [x for x in r.intervals() if x[0] == 'nav']
        c = common(r) + [
            (r.has(r'떨어뜨림 \(그리퍼 판정\)'), '떨어뜨림 감지 로그 없음'),
            (r.has(r'가지\[놓기 사전조건 \(매 tick\)\] 물건을 쥐고 있음 다시 필요 → 하던 자리 옆에 서기 멈춤'), '하던 이동을 멈추는 가지 로그 없음'),
            (any(x[4] is not None for x in navs), '자리로 가던 Nav2 를 취소하지 않음'),
            (len(r.starts('pick')) == 3, f'다시 집기를 안 함 (집기 {len(r.starts("pick"))}번, 3번이어야 함)'),
            (rec.get('drops') == 1, f'떨어뜨림 횟수 {rec.get("drops")}'),
            (t1 and t1['result'] == 'success' and t1['attempts'] == 2, f'1번 자리 컵: 2번째 집기로 성공해야 함: {t1}'),
            (rec.get('done') == 2, f'2/2 아님: {r.done_line()}')]
        ck.case('P4 운반 중 떨어뜨림 → 이동 취소 → 다시 집기', r, c, f'집기 {len(r.starts("pick"))}번, {t1 and t1["strategies"]}')
        show(r)

    if want('p5_battery'):
        # 두 번째 작업에서 식기함으로 가는 중 배터리 부족 → 그 tick 에 Nav2 취소 → 팔 접기 → 홈
        r = run_case(S, 'p5_battery', {'TS_ITEMS': 'cup', 'MOCK_BATTERY': '12.0', 'MOCK_BATTERY_LOW_AT_NAV': '3:9.0',
                                       'TS_CFG': json.dumps({'battery_topic': '/ts/mock_battery'})})
        rec = r.record or {}
        navs = [x for x in r.intervals() if x[0] == 'nav']
        sc = stop_then_next(r, 'nav')
        c = common(r) + [
            ('배터리 부족' in (rec.get('abort') or ''), f'중단 이유가 배터리 부족이 아님: {rec.get("abort")}'),
            (len(navs) >= 3 and navs[2][4] is not None, f'세 번째 Nav2(식기함 가는 중)를 취소하지 않음: {navs[:4]}'),
            (sc is not None and not sc[2], f'취소~정지 사이에 다른 동작: {sc and sc[2]}'),
            (sc is not None and sc[3] is not None and sc[3][1] == 'fold', f'정지 뒤 첫 동작이 팔 접기가 아님: {sc and sc[3]}'),
            (r.has('이동: home'), '홈으로 안 감'),
            ([t['result'] for t in rec.get('tasks', [])] == ['success', 'abort'], f'작업 기록: {rec.get("tasks")}'),
            ('1번 테이블, 2개 중 1개를 놓았습니다.' in r.says, f'결과 안내 없음: {r.says}')] + voice(r, False) + no_human(r)
        ck.case('P5 배터리 부족 → 하던 이동 취소 → 중단하고 홈 복귀', r, c, f'중단: {rec.get("abort")}')
        show(r)

    if want('p6_blocked_defer'):
        # 자리 막힘 → (든 접시는 다른 자리로) 그 자리 작업을 미룸 → 다른 자리 먼저 → 나중에 성공. 미룬 기록은 블랙보드(deferred)
        r = run_case(S, 'p6_blocked_defer', {'TS_ITEMS': ALL4, 'MOCK_BLOCK': 'table1_seat1:4', 'TS_CFG': json.dumps({'block_wait_s': 0.5})})
        rec = r.record or {}
        seats = [t['seat'] for t in succ(rec)]
        dfr = rec.get('deferred', [])
        c = common(r) + [
            (rec.get('done') == 8 and rec.get('complete'), f'8/8 아님: {r.done_line()}'),
            (seats[:4] == ['table1_seat2'] * 4, f'막힌 자리를 미루고 다른 자리를 먼저 해야 함: {seats}'),
            (dfr and all(d['seat'] == 'table1_seat1' for d in dfr), f'미룬 작업 기록(deferred)이 없거나 틀림: {dfr}'),
            (r.has(r'작업 결과: plate@table1_seat1 → retarget'), '작업 결과 가지(retarget) 로그 없음'),
            (r.has(r'가지\[자리 옆에 서기 방법\] .* 실패 → 기다렸다 다시 \(길 막힘\)'), '기다렸다 다시 가지 로그 없음'),
            (r.has(r'가지\[자리 옆에 서기 방법\] 빠지기 → 대기 자리 → 도킹 실패 → 위치 다시 맞추고 다시'), '자리 서기 다른 방법 가지 로그 없음'),
            (SAY_DONE in r.says, '다 했는데 완료 안내가 없음')] + no_human(r)
        ck.case('P6 자리 막힘 → 미룸 → 나중에 성공 (deferred 기록)', r, c, f'성공 순서 {[x[-1] for x in seats]}, 미룸 {len(dfr)}개')
        show(r)

    if want('p7_budget_voice'):
        r = run_case(S, 'p7_budget_voice', {'TS_ITEMS': ALL4, 'TS_CFG': json.dumps({'replan': {'time_budget_s': 14, 'home_reserve_s': 0}})})
        rec = r.record or {}
        dropped = rec.get('dropped', [])
        n_left = 8 - (rec.get('done') or 0)
        c = common(r) + [
            (bool(dropped), '시간 때문에 뺀 작업이 없음'),
            (f'1번 테이블, 8개 중 {8 - n_left}개를 놓았습니다.' in r.says, f'결과 안내 없음: {r.says}'),
            (r.has('리플랜: .*우선순위 낮은 것부터 뺌'), '뺀 결정 로그 없음'),
            (r.has('이동: home'), '홈으로 안 감')] + voice(r, False) + no_human(r)
        ck.case('P7 시간 부족 → 남은 것 포기 후 결과 안내', r, c, f'성공 {rec.get("done")}개, 뺀 것 {[d["item"][:2] + d["seat"][-1] for d in dropped]}')
        show(r)

    if want('p8_no_human'):
        # 전체 흐름: 실패를 여러 가지 섞어도 사람 개입 없이 끝까지 간다 (도움 요청 0, 부탁 문장 0, 잠금 없음, 홈 복귀)
        r = run_case(S, 'p8_no_human', {
            'TS_ITEMS': ALL4, 'MOCK_SEED': 5, 'MOCK_FAIL': 'pick:0.25,find:0.15,place_drop:0.1,pick_hold:0.1,nav:0.05',
            'MOCK_PARK_FAIL': 'holder_s2:2', 'MOCK_BLOCK': 'table1_seat2:1', 'MOCK_DROP': 'cup:1', 'MOCK_NAV_STALL': 'holder_s1:1',
            'TS_CFG': json.dumps({'holding_topic': '/ts/gripper_holding', 'drop_confirm_s': 0.1, 'nav_progress_s': 1.0,
                                  'block_wait_s': 0.5, 'item_spot': {'plate': 'holder_s2'}})}, timeout=400)
        rec = r.record or {}
        c = common(r) + [
            (not rec.get('abort') and not rec.get('latch'), f'중단·잠금됨: {rec.get("abort")}'),
            (r.has('이동: home'), '홈으로 안 감'),
            (rec.get('done', 0) >= 6, f'성공이 너무 적음: {r.done_line()}'),
            (any(x.endswith('놓았습니다.') or x == SAY_DONE for x in r.says), f'결과 안내 없음: {r.says}')] + no_human(r)
        ck.case('P8 전체 흐름: 실패 섞기 → 사람 개입 없이 끝까지', r, c, r.done_line()[17:90])
        show(r)


    # 물건 위치 시나리오 ①~④ (11/24 팀장): ① 처음 옆면에서 찾고, 안 닿으면 간격을 다시 줄이지 않고 닿는 옆면으로 바로 옮긴다.
    # 컵 위치는 map (식기함 판 x 0~0.60, y -0.20~0.20). 어느 옆면이든 판이 LIMO 왼편 (서는 방향은 places.yaml).
    for name, w, side, goal, title in [
            ('s1_here', '0.30:-0.10', None, None, '① 처음 옆면에서 닿음 → 그대로 집기'),
            ('s2_far', '0.30:0.15', '② 반대 긴 옆면', 'holder_s2', '② 물체가 판 안쪽 멀리 → 반대 긴 옆면으로 바로'),
            ('s4_low', '0.04:0.00', '④ 아래 짧은 옆면', 'holder_s4', '④ 물체가 벽 반대쪽 끝 → 아래 짧은 옆면으로 바로'),
            ('s3_wall', '0.56:0.00', None, None, '③ 물체가 벽 쪽 끝 → ③ 은 벽 때문에 못 섬, 닿는 옆면 없음 → 포기')]:
        if not want(name):
            continue
        r = run_case(S, name, {'TS_ITEMS': 'cup', 'MOCK_OBJ_W': 'cup:' + w,
                               'TS_CFG': json.dumps({'recheck_rounds': 0, 'block_wait_s': 0.3})}, timeout=240)
        rec = r.record or {}
        moved = r.has(r'로 바로 옮김 \(판 안쪽')
        if name == 's1_here':
            c = common(r) + [(rec.get('done') == 2, f'2/2 아님: {r.done_line()}'), (not moved, '옆면을 옮김')]
        elif name == 's3_wall':
            c = common(r) + [(rec.get('done') == 0, f'놓으면 안 됨: {r.done_line()}'), (not moved, '옆면을 옮김'),
                             (r.has('은 닿지만 설 수 없음'), '③ 막힘 안내 없음'), (r.has('닿는 다른 옆면 없음'), '옆면 없음 안내 없음'),
                             (not any(e[4].startswith('holder_s3') for e in r.starts('dock')), '벽 쪽 옆면으로 감')] + no_human(r)
        else:
            c = common(r) + [(rec.get('done') == 2, f'2/2 아님: {r.done_line()}'), (r.has(side + ' 로 바로 옮김'), f'{side} 로 안 옮김'),
                             (any(e[4].startswith(goal) for e in r.starts('dock')), f'{goal} 로 도킹 안 함')]
        ck.case('S' + name[1] + ' ' + title, r, c, r.done_line()[17:90])
        show(r)


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('safety', 'replan', 'ppa'):
        print(__doc__)
        return 2
    ck = Checker()
    only = set(sys.argv[2:])
    {'safety': suite_safety, 'replan': suite_replan, 'ppa': suite_ppa}[sys.argv[1]](ck, only)
    return ck.report()


if __name__ == '__main__':
    sys.exit(main())
