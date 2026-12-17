#!/usr/bin/env python3
"""results/<이름>/bt.log 에서 CheckFurniture·도킹 결과 한 줄. 사용: analyze_check.py 이름..."""
import re, sys, math
TX, TY, TYAW = 2.197, -0.017, 0.11   # 월드 식기함 참값
def row(name):
    s = open('/home/hyeokshin-kwon/limo_sim_find/results/%s/bt.log' % name, errors='ignore').read()
    s = re.sub(r'\[[A-Z]+\] \[[0-9.]+\] \[[a-z_]+\]: ', '', s)
    chk, dec = [], []
    for l in s.splitlines():
        if 'CheckFurniture' in l:
            m = re.search(r'찾은 자리 \((-?[\d.]+), (-?[\d.]+), (-?\d+)°\)', l)
            if '찾음 (맞은 장' in l and m:
                e = math.hypot(float(m.group(1)) - TX, float(m.group(2)) - TY) * 100
                chk.append('적용 오차 %.0fcm' % e)
            elif '안 받아들임' in l:
                chk.append('버림(%s)' % re.search(r'\((.*?);', l).group(1))
            elif '확인 못 함' in l:
                chk.append('확인못함→예상')
            elif '고침을 버리고' in l:
                chk.append('costmap버림')
            elif '근처에 없음' in l:
                chk.append('없음→도킹거부')
            elif '예상과 같음' in l:
                chk.append('예상과 같음')
    spots = re.findall(r'Dock\[holder\]: (holder_s\d) 주차 자리', s)
    ends = re.findall(r'Dock\[holder\]: 끝 \(라이다 기준\) 앞뒤 ([-+\d.]+) cm, 옆 ([-+\d.]+) cm, 방향 ([-+\d.]+)°', s)
    st = 'ok' if '빠짐 완료' in s else ('포기' if '작업 포기' in s else '미완')
    stuck = len(re.findall('제자리걸음', s))
    return '%-14s | 확인: %-34s | 도킹 면 %-12s | 끝 오차(앞뒤,옆,방향) %-26s | 제자리걸음 %d | %s' % (name, ' / '.join(chk) or '-', ','.join(spots) or '-', ' ; '.join('(%s,%s,%s)' % e for e in ends) or '-', stuck, st)
for n in sys.argv[1:]:
    try: print(row(n))
    except Exception as e: print(n, 'err', e)
