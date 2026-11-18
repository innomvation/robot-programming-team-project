"""OBB 초안 대조 사진: 회색 = 원래 상자, 초록 = 자동 OBB, 빨강 = spoon_head, 노랑 = 확인필요(원래 상자 그대로).
사용: python obb_sheet.py <drafts.json> <out.jpg> [개수=30] [seed=1119] [filter: all|flag|auto]
"""
import sys, json, random
import numpy as np, cv2

d = json.load(open(sys.argv[1])); out = sys.argv[2]
n = int(sys.argv[3]) if len(sys.argv) > 3 else 30
seed = int(sys.argv[4]) if len(sys.argv) > 4 else 1119
flt = sys.argv[5] if len(sys.argv) > 5 else 'all'
keys = sorted(d)
if flt == 'flag':
    keys = [k for k in keys if any(s['probs'] for s in d[k]['shapes'])]
elif flt == 'auto':
    keys = [k for k in keys if not any(s['probs'] for s in d[k]['shapes'])]
random.Random(seed).shuffle(keys)
tiles = []
for k in keys[:n]:
    v = d[k]; im = cv2.imread(v['image'])
    for b in v['hbb']:
        cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (160, 160, 160), 1)
    for s in v['shapes']:
        p = np.array(s['points'], np.int32)
        col = (0, 0, 255) if s['label'] == 'spoon_head' else ((0, 220, 0) if s['auto'] else (0, 230, 255))
        cv2.polylines(im, [p], True, col, 2)
    flag = sorted({q for s in v['shapes'] for q in s['probs']})
    cv2.putText(im, k.replace('/', ' '), (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    if flag:
        cv2.putText(im, 'CHECK', (5, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 230, 255), 2)
    tiles.append(cv2.resize(im, (320, 240)))
while len(tiles) % 6:
    tiles.append(np.zeros_like(tiles[0]))
rows = [np.hstack(tiles[i:i + 6]) for i in range(0, len(tiles), 6)]
cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
