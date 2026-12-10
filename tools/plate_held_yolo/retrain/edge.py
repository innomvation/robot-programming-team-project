import cv2, numpy as np, os, sys
from masks import hold_frames

def rim_x(full):
    """쥔 구간 프레임들의 시간 중앙값 그림 → 접시 왼쪽 테두리 (어두움→밝음 경계)가 줄마다 어디인지. 움직이는 배경은 중앙값에서 흐려진다."""
    g = np.median(np.array([cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in full[::2]]), axis=0).astype(np.float32)
    g = cv2.GaussianBlur(g, (9, 9), 0)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=5)
    H, W = g.shape; xs = []
    for y in range(int(0.08 * H), int(0.92 * H), 8):
        row = gx[y, int(0.22 * W):int(0.97 * W)]
        xs.append((y, int(0.22 * W) + int(np.argmax(row)), float(row.max())))
    return g, xs

def box_from(xs, W=640, H=480):
    pts = np.array([[x, s] for _, x, s in xs]); thr = np.percentile(pts[:, 1], 40)
    good = pts[pts[:, 1] >= thr, 0]
    x1 = int(np.percentile(good, 12))
    return max(0, x1 - 6), 0, W, H

if __name__ == '__main__':
    eps = [int(a) for a in sys.argv[1:]]; tiles = []
    for ep in eps:
        close, n, idx, small, full = hold_frames(ep)
        g, xs = rim_x(full); b = box_from(xs)
        vis = full[len(full) // 2].copy()
        for y, x, s in xs: cv2.circle(vis, (x, y), 4, (0, 255, 0), -1)
        cv2.rectangle(vis, (b[0], b[1] + 2), (b[2] - 2, b[3] - 2), (0, 0, 255), 3)
        vis = cv2.resize(vis, (320, 240)); cv2.putText(vis, 'ep%d x1=%d (%.2fW)' % (ep, b[0], b[0] / 640.0), (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1); tiles.append(vis)
    cols = 4; rows = [np.hstack(tiles[i:i + cols] + [np.zeros_like(tiles[0])] * (cols - len(tiles[i:i + cols]))) for i in range(0, len(tiles), cols)]
    cv2.imwrite(os.environ.get('OUTJPG', '/tmp/edge_sheet.jpg'), np.vstack(rows)); print('saved', len(eps))
