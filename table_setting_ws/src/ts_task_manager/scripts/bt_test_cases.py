#!/usr/bin/env python3
"""가짜 서버 + BT 를 띄워 시나리오별로 돌리고, 로그로 결과를 판정한다. test_safety.sh / test_replan.sh 가 부른다.

사용: bt_test_cases.py safety|replan [시나리오 이름 ...]
로그: $TS_TEST_DIR/<묶음>/<시나리오>/{bt.log, mock.log, runs/runs.jsonl}  (기본 /tmp/ts_bt_tests)
판정 근거는 세 가지다: BT 로그(say 줄), 가짜 서버의 MOTION 줄(동작 시작·취소요청·정지 시각), 결과 기록 runs.jsonl 마지막 줄.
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
MOTION_KINDS = ('nav', 'align', 'find', 'pick', 'place', 'fold', 'carry')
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


def run_case(suite, name, env, table=1, seats=2, timeout=150):
    d = os.path.join(BASE, suite, name)
    os.makedirs(os.path.join(d, 'runs'), exist_ok=True)
    for f in ('bt.log', 'mock.log', 'runs/runs.jsonl'):
        if os.path.exists(os.path.join(d, f)):
            os.remove(os.path.join(d, f))
    e = dict(os.environ)
    e.update({'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '77'), 'MOCK_TIME': os.environ.get('MOCK_TIME', '0.15'),
              'TS_LOG_DIR': os.path.join(d, 'runs'), 'PYTHONUNBUFFERED': '1'})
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
            subprocess.run([sys.executable, os.path.join(HERE, 'order.py'), str(table), str(seats)], env=e,
                           check=True, stdout=subprocess.DEVNULL)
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
        # 집기가 스스로 안 끝나 시간 초과 → 취소 → 가짜 서버가 1.5 s 더 움직이다 멈춤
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
            (r.record and '집기 결과 모름' in (r.record.get('abort') or ''), '중단 이유가 "집기 결과 모름"이 아님'),
            (not r.has('이동: home'), '쥐었는지 모르는데 홈으로 감')]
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
        r = run_case(S, '2_slow_accept', {'TS_ITEMS': 'cup', 'MOCK_SLOW_ACCEPT': 'pick:20',
                                          'TS_CFG': json.dumps(dict(fast, timeouts_s={'pick': 1.5}))})
        iv = [x for x in r.intervals() if x[0] == 'pick']
        ok = bool(iv)
        c = common(r) + [
            (ok, '집기 서버가 goal 을 시작하지 않음'),
            (r.has('포기한 뒤에 goal 응답이 늦게 옴 → 바로 취소'), 'BT 가 늦은 응답을 바로 취소했다는 기록이 없음'),
            (ok and iv[0][4] is not None and iv[0][4] - iv[0][2] < 0.5, f'늦게 시작한 집기가 바로 취소되지 않음: {iv[:1]}'),
            (len(iv) == 1, f'집기를 또 보냄: {len(iv)}번'),
            (len(r.lines('PickObject 실패')) == 1 and r.has('PickObject 실패: 시간 초과 .*멈춤 확인됨'),
             f'집기 실패 줄이 정확히 한 번(시간 초과, 멈춤 확인됨)이 아님: {r.lines("PickObject 실패")}'),
            (not r.has('집음:') and not r.has('PickObject 실패: 액션 상태'), '포기한 goal 의 결과를 해석함 (running 으로 되돌아감)'),
            (ok and (next_start_after(r, iv[0][3], iv[0][1]) or ('', 'carry'))[1] == 'carry', '집기 정지 뒤 첫 동작이 carry 가 아님')]
        ck.case('2 goal 응답 지연 (시간 제한보다 늦음)', r, c,
                f'시작→취소요청 {iv[0][4] - iv[0][2]:.2f} s, 집기 실패 줄 {len(r.lines("PickObject 실패"))}개' if ok and iv[0][4] else '')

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
            (any('멈췄는지 확인하지 못해' in h for h in rec.get('helps', [])), f'도움 요청 문장 없음: {rec.get("helps")}')]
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
            (any('팔을 안전한 자세로 접었는지 확인하지 못해' in h for h in rec.get('helps', [])), f'도움 요청 문장 없음: {rec.get("helps")}')]
        ck.case(f'{n[0]} 팔 정리 {label}', r, c, f'중단: {rec.get("abort")}, nav {len(r.starts("nav"))}번, 집기 {len(r.starts("pick"))}번')

    if want('7a_plain'):
        r = run_case(S, '7a_plain', {'TS_ITEMS': ALL4})
        rec = r.record or {}
        c = common(r) + [(rec.get('done') == 8 and rec.get('complete'), f'8/8 아님: {r.done_line()}'),
                         (r.has('이동: home'), '홈으로 안 감')]
        ck.case('7a 회귀: 실패 없음 2자리 × 4종', r, c, r.done_line()[-70:])

    if want('7b_fail_mix'):
        r = run_case(S, '7b_fail_mix', {'TS_ITEMS': ALL4, 'MOCK_SEED': 3, 'MOCK_FAIL': 'pick:0.3,place_drop:0.2,find:0.2'},
                     timeout=240)
        rec = r.record or {}
        c = common(r) + [(not rec.get('abort'), f'중단됨: {rec.get("abort")}'),
                         (rec.get('done', 0) >= 6, f'성공이 너무 적음: {r.done_line()}'),
                         (r.has('이동: home'), '홈으로 안 감')]
        ck.case('7b 회귀: 실패 섞기 (SEED 3)', r, c, r.done_line()[-90:])


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('safety', 'replan'):
        print(__doc__)
        return 2
    ck = Checker()
    only = set(sys.argv[2:])
    {'safety': suite_safety, 'replan': globals().get('suite_replan')}[sys.argv[1]](ck, only)
    return ck.report()


if __name__ == '__main__':
    sys.exit(main())
