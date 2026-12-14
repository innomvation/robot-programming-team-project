#!/usr/bin/env python3
"""teach_record.py 기록에서 1 s 가까이 멈춘 자세를 뽑아, 자세마다 손끝 위치·모터 한계 밖 여부·LIMO 몸통 충돌(여유 0)을 바로 알려 준다.
usage: python3 teach_check.py <기록.jsonl>   (데스크탑이나 컨테이너, ROS 필요 없음)
한계 밖이면 그 자세는 데몬이 거부한다 → 리드에게 바로 알리고 다시 잡거나 안쪽으로 고친다 (11/18: 어깨 -1.99 를 기록 뒤에야 알았다).
"""
import json, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import omx_ik, limo_body
rows = [json.loads(l) for l in open(sys.argv[1]) if '"q"' in l]
segs = []; s = 0
for i in range(1, len(rows) + 1):
    mv = i == len(rows) or max(abs(a - b) for a, b in zip(rows[i]['q'], rows[i - 1]['q'])) > 0.012 or abs(rows[i]['g'] - rows[i - 1]['g']) > 0.03
    if mv:
        if rows[i - 1]['t'] - rows[s]['t'] >= 0.8: segs.append((s, i - 1))
        s = i
for k, (a, b) in enumerate(segs):
    q = rows[b]['q']; x, y, z = omx_ik.fk(q)
    over = [('%d번 %.2f (한계 %.2f~%.2f)' % (11 + j, q[j], lo, hi)) for j, (lo, hi) in enumerate(omx_ik.LIMITS.values()) if not lo <= q[j] <= hi]
    col = limo_body.collision(q, -0.145, 0.01, 0.0)
    print('%d: %5.1f~%5.1f s 손끝 (%.3f, %.3f) 높이 %.3f 그리퍼 %.2f | %s | %s | q %s' % (k, rows[a]['t'], rows[b]['t'], x, y, z + 0.145, rows[b]['g'],
          '한계 밖: ' + ', '.join(over) if over else '한계 안', '몸통: ' + col if col else '몸통 안 닿음', [round(v, 3) for v in q]))
