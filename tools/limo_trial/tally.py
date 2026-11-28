#!/usr/bin/env python3
"""results.jsonl 을 라벨별로 집계한다 (몇 번 중 몇 번 쥠). 쥠 = 컵은 끝 그리퍼 > 0.30 (컵이 손가락을 막아 0.37~0.46), 접시는 < 0.2."""
import json, os, collections
p = os.path.expanduser('~/limo_run/results.jsonl')
rows = [json.loads(l) for l in open(p)] if os.path.exists(p) else []
by = collections.defaultdict(list)
for r in rows:
    by[(r['label'], r['kind'], r['horizon'], r['dz'], r['refine'])].append(r)
print('%-14s %-6s %-5s %-4s %-6s | 접근 성공 | 쥠 / 접근 성공 | 닫는 스텝' % ('라벨', '물체', 'hz', 'dz', '보정'))
for (lab, kind, hz, dz, ref), rs in sorted(by.items()):
    ok = [r for r in rs if r['approach_ok']]; held = [r for r in ok if r.get('held')]
    print('%-14s %-6s %-5s %-4s %-6s | %d/%d | %d / %d | %s' % (lab, kind, hz, dz, ref, len(ok), len(rs), len(held), len(ok), [r['close_step'] for r in ok]))
