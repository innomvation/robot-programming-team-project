#!/usr/bin/env python3
"""[시뮬 전용] 월드의 식기함·식탁을 11/23 실측 높이로: 판 윗면 식기함 16.7·식탁 16.2 cm, 검은 띠 9.2 cm ~ 윗면 (다리 컵 9.4 는 그대로).
raise_furniture.py 입력.wbt 출력.wbt"""
import re, sys
s = open(sys.argv[1]).read()
for name, top in (('HOLDER', 0.167), ('TABLE', 0.162)):
    a = s.index('DEF %s Solid' % name); b = s.index('\n}', a)
    t = s[a:b]
    t, n1 = re.subn(r'translation 0 0 0\.104 ', 'translation 0 0 %.4f ' % (top - 0.01), t)
    t, n2 = re.subn(r'(translation [-\d.]+ [-\d.]+ )0\.052( children)', r'\g<1>%.4f\2' % ((top + 0.092) / 2), t)
    t, n3 = re.subn(r' 0\.084 \}', ' %.4f }' % (top - 0.092), t)
    assert n1 == 2 and n2 == 8 and n3 == 8, (name, n1, n2, n3)
    s = s[:a] + t + s[b:]
open(sys.argv[2], 'w').write(s)
