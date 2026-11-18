#!/usr/bin/env python3
"""run_rand_batch.sh 결과 -> 표와 실패 분류 (11/18 (3) 무작위 시험). usage: summarize_rand.py OUTROOT [OUTROOT ...]

찾기 성공 = 물체 지도가 이번 실행에서 그 물체를 확인/갱신했고 지도 오차 5 cm·5도 안.
주차 오차 = 정답 물체 자세로 옮긴 목표 ↔ 정답 LIMO 자세 (SEMMAP park 줄). 세팅 성공 = 정답 식탁 기준 4개 모두 3 cm 안 + 식탁 위.
"""
import glob
import os
import re
import sys

import numpy as np


def parse(d):
    f = os.path.join(d, 'result.txt')
    if not os.path.exists(f):
        return None
    t = open(f).read()
    rl = open(os.path.join(d, 'runner.log')).read() if os.path.exists(os.path.join(d, 'runner.log')) else ''
    r = {'id': int(os.path.basename(d)), 'text': t}
    m = re.search(r'SEMMAP localize ([\d.-]+) s, holder find ([\w.]+) s, table find ([\w.]+) s', t)
    r['t_loc'] = float(m.group(1)) if m else None
    r['t_hfind'] = float(m.group(2)) if m and m.group(2) != 'None' else None
    r['t_tfind'] = float(m.group(3)) if m and m.group(3) != 'None' else None
    r['loc_ok'] = '위치 찾기 converged' in rl
    r['map'] = {n: (float(a), float(b), float(c), float(e), int(s)) for n, a, b, c, e, s in
                re.findall(r'SEMMAP maperr (\w+) ([\d.]+) cm ([\d.]+) deg moved ([\d.]+) cm ([\d.]+) deg seen (\d+)', t)}
    r['parks'] = [(w, n, float(a), float(b), float(c)) for w, n, a, b, c in
                  re.findall(r'SEMMAP park (.*?) \| (\w+) \| ([\d.]+) cm ([\d.]+) deg lat ([-\d.]+) cm', t)]
    r['truth'] = re.findall(r'SEMMAP truth (\w+)\s+error ([\d.]+) cm on table (\w+) -> (\w+)', t)
    m = re.search(r'SEMMAP truth SUMMARY (\d+)/(\d+)', t)
    r['n_ok'] = int(m.group(1)) if m else 0
    m = re.search(r'setting total \(start -> last place\) ([\d.]+)', t)
    r['t_set'] = float(m.group(1)) if m else None
    ends = re.findall(r'\[\s*([\d.]+) sim\] SCENARIO END', rl)
    r['t_end'] = float(ends[-1]) if ends else None
    m = re.search(r'STOPPED: (.*)', t)
    r['stop'] = m.group(1) if m else None
    r['picks'] = re.findall(r'PICK (\w+)\s+집기 (\d+)번: 그리퍼 판정 잡음 (\d+), 실제로 들림 (\d+)', t)
    r['searched'] = re.search(r'SEMMAP searched (\[.*?\])', t).group(1) if 'SEMMAP searched' in t else '[]'
    r['watch'] = re.search(r'SEMMAP carry watch (.*)', t).group(1) if 'SEMMAP carry watch' in t else '[]'
    r['drops'] = re.findall(r"운반 중 떨어뜨림 \((.*?)\)", t)
    r['edge'] = re.search(r'SEMMAP edge src (.*)', t).group(1).strip() if 'SEMMAP edge src' in t else ''
    m = re.search(r'LOC  위치 추정(?:\(AMCL\))? 오차 정답 대비: 평균 ([\d.]+) cm, 최대 ([\d.]+) cm', t)
    r['loc_err'] = (float(m.group(1)), float(m.group(2))) if m else None
    m = re.search(r'SEMMAP locmatch (.*) truth_moved (.*)', t)
    r['locmatch'], r['truth_moved'] = None, None
    if m:
        import json
        try:
            r['locmatch'] = json.loads(m.group(1))
            r['truth_moved'] = json.loads(m.group(2))
        except ValueError:
            pass
    m = re.search(r'SEMMAP locstate (.*)', t)
    r['locstate'] = {}
    if m:
        import json
        try:
            r['locstate'] = json.loads(m.group(1))
        except ValueError:
            pass
    return r


def moved_ok(r):
    """가구 기준 위치 찾기가 옮겨진 가구를 맞혔나: 하나만 옮긴 시험에서 (믿은 무리 = 안 옮긴 것) 판정이 정답과 같으면 True. 모르면 None."""
    lm, tm = r.get('locmatch'), r.get('truth_moved')
    if not lm or tm is None or lm.get('relative') or len(tm) != 1:
        return None
    ver = set(lm.get('verified') or [])
    if tm[0] not in ver:          # 옮긴 것을 이번 맞추기에서 못 봄 -> 판정할 수 없음 (빼고 셈)
        return None
    return set(lm.get('moved') or []) == {tm[0]}


def compact(label, runs):
    N = len(runs)
    f = lambda k: '%d/%d' % (k, N)
    le = [r['loc_err'][0] for r in runs if r['loc_err']]
    mo = [moved_ok(r) for r in runs]
    mo = [x for x in mo if x is not None]
    ph = np.array([(a, b) for r in runs for (w, n, a, b, c) in r['parks'] if n == 'holder'])
    pt = np.array([(a, b) for r in runs for (w, n, a, b, c) in r['parks'] if n.startswith('table')])
    ok3 = lambda p: '%d/%d' % (int(np.sum((p[:, 0] <= 3) & (p[:, 1] <= 2))), len(p)) if len(p) else '-'
    items = {}
    for r in runs:
        for it, e, on, ok in r['truth']:
            items.setdefault(it, []).append(ok == 'PASS')
    tl = [r['t_end'] for r in runs if r['t_end']]
    tf = [r['t_loc'] for r in runs if r['t_loc'] and r['t_loc'] > 0 and r['loc_ok']]
    imp = [int(m) for r in runs for m in re.findall(r'SEMMAP impossible_draws (\d+)', r['text'])]
    tabs_ok = sum(found(r, 'table1') and found(r, 'table2') for r in runs)
    trk = sum((r['locstate'].get('track_lines') or {}).get('n_fix', 0) for r in runs)
    return '| %s | %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
        label, N, f(sum(r['loc_ok'] for r in runs)), ('%.0f / %.0f' % (np.median(tf), max(tf))) if tf else '-',
        f(sum(found(r, 'holder') for r in runs)), f(tabs_ok),
        ('%d/%d' % (sum(mo), len(mo))) if mo else '-', ('%.1f / %.1f' % (np.median(le), max(le))) if le else '-',
        ok3(ph), ok3(pt), f(sum(r['n_ok'] == 4 for r in runs)),
        ', '.join('%s %d' % (k[:4], sum(v)) for k, v in items.items()), ('%.0f' % np.median(tl)) if tl else '-', trk or '-',
        ('%.1f' % (sum(imp) / len(imp))) if imp else '-')


def compare(args):
    print('| 조건 | 시험 | 위치·가구 찾기 | 찾기까지 시간 중앙/최대 (s) | 식기함 찾기 (5 cm·5도) | 식탁 1·2 찾기 | 옮긴 가구 맞힘 | 위치 오차 중앙/최대 (cm) | 식기함 주차 3cm·2도 | 식탁 주차 3cm·2도 | 1명 성공 | 물건별 성공 | 전체 시간 중앙 (s) | 트랙 선 고침 | 불가능 배치 (유효 1개당) |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    for a in args:
        label, _, root = a.partition('=')
        runs = []
        for rt in root.split(','):
            for d in sorted(glob.glob(os.path.join(rt, '[0-9]*')), key=lambda x: int(os.path.basename(x))):
                r = parse(d)
                if r:
                    runs.append(r)
        if runs:
            print(compact(label, runs))


def found(r, n):
    m = r['map'].get(n)
    return bool(m and m[4] > 0 and m[0] <= 5.0 and m[1] <= 5.0)


def classify(r):
    """실패 원인 (첫 원인 하나)."""
    if not r['loc_ok']:
        return '위치 찾기 실패'
    if not found(r, 'holder'):
        return '식기함 지도 틀림/못 찾음'
    if not found(r, 'table1'):
        return '식탁 지도 틀림/못 찾음'
    if r['stop']:
        return '주행 멈춤: ' + re.sub(r'^.*?: \w+: ', '', r['stop'])
    bad = [it for it, e, on, ok in r['truth'] if ok != 'PASS']
    if r['drops'] and bad:
        return '운반 중 떨어뜨림 (%s)' % ','.join(bad)
    notheld = [it for it, n, h, l in r['picks'] if int(l) < int(n)]
    for it in bad:
        if it in notheld or it not in [p[0] for p in r['picks']]:
            return '집기 실패 (%s)' % it
    if bad:
        return '놓기 위치 3 cm 넘음 (%s)' % ','.join(bad)
    return None


def main():
    if sys.argv[1:2] == ['--compare']:
        return compare(sys.argv[2:])
    runs = []
    for root in sys.argv[1:]:
        for d in sorted(glob.glob(os.path.join(root, '[0-9]*')), key=lambda x: int(os.path.basename(x))):
            r = parse(d)
            if r:
                runs.append(r)
    N = len(runs)
    if not N:
        print('결과 없음')
        return
    pct = lambda k: '%d/%d (%.0f %%)' % (k, N, 100.0 * k / N)
    print('시험 %d 번 (빠른 실물형, 식탁 1·2·식기함 ±0.3 m·±20도, 출발 무작위, 센서·바퀴 잡음)\n' % N)
    print('| 항목 | 값 |')
    print('|---|---|')
    print('| 위치 찾기 성공 | %s |' % pct(sum(r['loc_ok'] for r in runs)))
    print('| 식기함 찾기 성공 (확인 + 지도 오차 5 cm·5도 안) | %s |' % pct(sum(found(r, 'holder') for r in runs)))
    print('| 식탁 1 찾기 성공 | %s |' % pct(sum(found(r, 'table1') for r in runs)))
    for n in ('holder', 'table1'):
        e = np.array([r['map'][n][:2] for r in runs if n in r['map'] and r['map'][n][4] > 0])
        if len(e):
            print('| %s 지도 오차 중앙 / 최대 | %.1f / %.1f cm, %.1f / %.1f 도 |' % (n, np.median(e[:, 0]), e[:, 0].max(), np.median(e[:, 1]), e[:, 1].max()))
    for kind, key in (('식기함 주차', 'holder'), ('식탁 자리 주차', 'table1')):
        p = np.array([(a, b, abs(c)) for r in runs for (w, n, a, b, c) in r['parks'] if n == key])
        if len(p):
            print('| %s 오차 중앙 / 최대 (정답 기준) | %.1f / %.1f cm (옆 %.1f / %.1f cm), %.1f / %.1f 도, %d 번 |' % (
                kind, np.median(p[:, 0]), p[:, 0].max(), np.median(p[:, 2]), p[:, 2].max(), np.median(p[:, 1]), p[:, 1].max(), len(p)))
            print('| %s 3 cm·2도 안 비율 | %d/%d |' % (kind, int(np.sum((p[:, 0] <= 3) & (p[:, 1] <= 2))), len(p)))
    print('| 1명 세팅 성공 (4개 모두 정답 3 cm 안) | %s |' % pct(sum(r['n_ok'] == 4 for r in runs)))
    items = {}
    for r in runs:
        for it, e, on, ok in r['truth']:
            items.setdefault(it, []).append(ok == 'PASS')
    print('| 물건별 놓기 성공 | %s |' % ', '.join('%s %d/%d' % (k, sum(v), len(v)) for k, v in items.items()))
    for k, lab in (('t_loc', '위치 찾기'), ('t_hfind', '식기함 찾기'), ('t_tfind', '식탁 찾기'), ('t_set', '세팅 (주문 -> 마지막 놓기)'), ('t_end', '전체 (시작 -> 끝)')):
        v = [r[k] for r in runs if r[k] is not None]
        if v:
            print('| 시간 %s 중앙 / 최대 (시뮬 s) | %.1f / %.1f |' % (lab, np.median(v), max(v)))
    ed = [s for r in runs for s in r['edge'].split(',') if s]
    if ed:
        print('| 식탁 옆면 맞추기 앞뒤 기준 | %s |' % ', '.join('%s %d' % (k, ed.count(k)) for k in sorted(set(ed))))
    import ast
    conf = {}
    for r in runs:
        try:
            for ent in ast.literal_eval(r['watch']):
                if ent[1] == 'end':
                    conf[(ent[2], ent[3])] = conf.get((ent[2], ent[3]), 0) + 1
        except Exception:  # noqa: BLE001
            pass
    if conf:
        print('| 운반 끝 손목 카메라 판정 vs 정답 (카메라빠짐/쥠 x 정답쥠/빠짐) | %s |' % ', '.join('%s·%s %d' % (a, b, n) for (a, b), n in sorted(conf.items())))
    nd = sum(len(r['drops']) for r in runs)
    print('| 운반 중 떨어뜨림 알아챔 (그리퍼) | %d 번 (%s) |' % (nd, '; '.join('%d: %s' % (r['id'], d) for r in runs for d in r['drops'])[:400] or '-'))
    srch = [r['id'] for r in runs if r['searched'] != '[]']
    print('| 찾기 모드(기대 자리에 없음)까지 간 시험 | %s |' % (srch or '없음'))
    print('\n실패 분류 (첫 원인):\n')
    cls = {}
    for r in runs:
        c = classify(r)
        if c:
            cls.setdefault(c, []).append(r['id'])
    print('| 원인 | 수 | 시험 번호 |')
    print('|---|---|---|')
    for c, ids in sorted(cls.items(), key=lambda kv: -len(kv[1])):
        print('| %s | %d | %s |' % (c, len(ids), ' '.join(map(str, ids))))


if __name__ == '__main__':
    main()
