#!/usr/bin/env python3
"""같은 자세 비교용 렌더 월드: 시나리오 월드(.wbt)를 복사해
- LIMO 를 supervisor 로 (pose_render.py 가 LIMO 몸통·물건을 제자리에 붙잡고 옮긴다), 시나리오 감독 로봇은 뺀다
- 물건(접시·컵·수저)의 physics 를 빼서 팔이 지나가도 안 밀리게, 식기함·식탁 충돌 모양도 빼서 팔이 끼지 않게 (보기만 비교)
원본 월드는 건드리지 않는다.
usage: make_render_world.py IN.wbt OUT.wbt [--physics]   (--physics = 물건 physics·충돌 모양 그대로: 닫힌 고리 시험용)"""
import os
import re
import sys

src, out = sys.argv[1:3]
w = open(src).read()
pkg = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
w = re.sub(r'EXTERNPROTO "(\.\./)+protos/', 'EXTERNPROTO "%s/protos/' % pkg, w)
w = re.sub(r'(url \[? *")(?!/|https?:)', lambda m: m.group(1) + '%s/worlds/generated/' % pkg, w)   # 질감 상대 경로 -> 절대
w = re.sub(r'Robot \{\s*name "scenario_sup".*?\n\}\n?', '', w, flags=re.S)
w = w.replace('  controller "<extern>"\n  armMount', '  controller "<extern>"\n  supervisor TRUE\n  armMount', 1)
if '--physics' not in sys.argv:
    w = re.sub(r'\n  physics Physics \{[^}]*\}', '', w)
    w = re.sub(r'\n  boundingObject (?!Plane)[^\n]*', '', w)   # 바닥(Plane)은 남김: LIMO 가 서 있어야 함
open(out, 'w').write(w)
print(out)
