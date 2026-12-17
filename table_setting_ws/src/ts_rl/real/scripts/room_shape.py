# Turn a SLAM map into a clean "room" map: long straight walls, floor reachable from the robot only,
# outline straightened to the dominant wall direction, furniture blobs kept, table + cups added for navigation.
# usage: room_shape.py MAP.yaml OUT_PREFIX CUPS.json START_X START_Y
import json, math, sys
import cv2, numpy as np, yaml
from PIL import Image
from scipy import ndimage

src, outp, cups_json, sx_m, sy_m = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
y = yaml.safe_load(open(src)); im = np.array(Image.open(src.replace('.yaml', '.pgm'))); H, W = im.shape
res = float(y['resolution']); ox, oy = y['origin'][:2]
occ, free = im < 100, im > 250
px = lambda x, yv: (int((x - ox) / res), H - 1 - int((yv - oy) / res))

# 1. long straight walls (>= 50 cm) and their dominant direction
segs = cv2.HoughLinesP(occ.astype(np.uint8) * 255, 1, np.pi / 180, threshold=12,
                       minLineLength=int(0.5 / res), maxLineGap=int(0.15 / res)).reshape(-1, 4)
L = np.hypot(segs[:, 2] - segs[:, 0], segs[:, 3] - segs[:, 1])
A = np.arctan2(segs[:, 3] - segs[:, 1], segs[:, 2] - segs[:, 0]) % (np.pi / 2)
dom = math.atan2((L * np.sin(4 * A)).sum(), (L * np.cos(4 * A)).sum()) / 4
print('long wall segments', len(segs), 'dominant angle %.1f deg' % math.degrees(dom))

# 2. floor reachable from the robot without crossing thickened obstacles (no leaks through wall gaps)
walls = np.zeros(occ.shape, np.uint8)
for s in segs:
    cv2.line(walls, (int(s[0]), int(s[1])), (int(s[2]), int(s[3])), 1, 2)
block = ndimage.binary_dilation(occ | (walls > 0), iterations=2)
fl = free & ~block
lab, n = ndimage.label(fl); sx, sy = px(sx_m, sy_m)
k = lab[sy, sx] or 1 + int(np.argmax(ndimage.sum(fl, lab, range(1, n + 1))))
room = ndimage.binary_dilation(lab == k, iterations=3)
room = ndimage.binary_fill_holes(ndimage.binary_closing(room, iterations=4))

# 3. outline -> polygon (12 cm tolerance) -> edges within 25 deg of the wall grid snapped onto it
cs, _ = cv2.findContours(room.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
c = max(cs, key=cv2.contourArea)
poly = cv2.approxPolyDP(c, 0.12 / res, True)[:, 0, :].astype(float)
lines = []
for i in range(len(poly)):
    p, q = poly[i], poly[(i + 1) % len(poly)]
    a = math.atan2(q[1] - p[1], q[0] - p[0]); a2 = dom + round((a - dom) / (math.pi / 2)) * math.pi / 2
    a = a2 if abs(math.atan2(math.sin(a - a2), math.cos(a - a2))) < math.radians(25) else a
    lines.append(((p + q) / 2, np.array([math.cos(a), math.sin(a)])))
V = []
for i in range(len(lines)):
    (p1, d1), (p2, d2) = lines[i - 1], lines[i]; M = np.c_[d1, -d2]
    V.append(p2 if abs(np.linalg.det(M)) < 0.2 else p1 + d1 * np.linalg.solve(M, p2 - p1)[0])
V = np.round(np.array(V)).astype(np.int32)

out = np.full(im.shape, 205, np.uint8); m = np.zeros(im.shape, np.uint8); cv2.fillPoly(m, [V], 1); out[m > 0] = 254
inside = ndimage.binary_erosion(m > 0, iterations=3)
ol, kk = ndimage.label(occ & inside); sz = ndimage.sum(occ, ol, range(1, kk + 1))
out[ndimage.binary_closing(np.isin(ol, 1 + np.where(sz >= 6)[0]), iterations=1)] = 0   # furniture, specks dropped
cv2.polylines(out, [V], True, 0, 2)

hdr = 'mode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % (res, ox, oy)
Image.fromarray(out).save(outp + '.pgm'); open(outp + '.yaml', 'w').write('image: %s.pgm\n' % outp.split('/')[-1] + hdr)
yy, xx = np.mgrid[0:H, 0:W]; X = ox + (xx + 0.5) * res; Y = oy + (H - 1 - yy + 0.5) * res
nav = out.copy(); nav[((X - 1.05) / 0.36) ** 2 + ((Y + 0.19) / 0.525) ** 2 <= 1] = 0      # table top (depth camera)
for cc in json.load(open(cups_json))['cups']:
    if cc['row'] == 0:
        nav[(X - cc['x']) ** 2 + (Y - cc['y']) ** 2 <= 0.058 ** 2] = 0                   # cup pyramid footprint
Image.fromarray(nav).save(outp + '_nav.pgm'); open(outp + '_nav.yaml', 'w').write('image: %s_nav.pgm\n' % outp.split('/')[-1] + hdr)

gap = np.full((H, 6, 3), 128, np.uint8); vis = cv2.cvtColor(im, cv2.COLOR_GRAY2RGB)
for s in segs:
    cv2.line(vis, (int(s[0]), int(s[1])), (int(s[2]), int(s[3])), (255, 0, 0), 1)
row = np.hstack([vis, gap, np.dstack([out] * 3), gap, np.dstack([nav] * 3)])
Image.fromarray(row).resize((row.shape[1] * 2, H * 2), 0).save(outp + '_compare.png')
print('polygon vertices', len(V), 'room area %.1f m2' % (m.sum() * res * res))
