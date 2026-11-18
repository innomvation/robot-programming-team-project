#!/usr/bin/env python3
"""실물 프레임 | 시뮬 렌더 나란히 붙인 비교 그림 (+ 50% 겹침).
usage: compare.py REAL_DIR SIM_DIR OUT.png IDX1,IDX2,... [label]"""
import sys

from PIL import Image, ImageDraw

rd, sd, out, ids = sys.argv[1:5]
label = sys.argv[5] if len(sys.argv) > 5 else ''
ids = [int(i) for i in ids.split(',')]
W, H = 320, 240
m = Image.new('RGB', (W * 3, H * len(ids) + 20), 'white')
d = ImageDraw.Draw(m)
d.text((5, 4), 'real | sim | overlay   %s' % label, fill='black')
for k, i in enumerate(ids):
    a = Image.open('%s/%04d.jpg' % (rd, i)).convert('RGB').resize((W, H))
    b = Image.open('%s/%04d.jpg' % (sd, i)).convert('RGB').resize((W, H))
    for c, im in enumerate((a, b, Image.blend(a, b, 0.5))):
        m.paste(im, (c * W, 20 + k * H))
    d.text((4, 24 + k * H), str(i), fill='yellow')
m.save(out)
