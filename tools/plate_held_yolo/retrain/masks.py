import cv2, csv, json, numpy as np, os, sys
D = os.path.expanduser('~/Downloads/omx_f_close_plate_trim56_full')
src = {int(k): v for k, v in json.load(open(D + '/trim_source_index.json')).items()}
rep = {int(r['episode_index']): r for r in csv.DictReader(open(D + '/trim_report.csv')) if r['keep'] == 'True'}
V = D + '/videos/chunk-000/observation.images.camera1/episode_%06d.mp4'

def hold_frames(ep, step=4, after_close=45, size=(160, 120)):
    r = rep[src[ep]]; close = int(r['kc']) - int(r['start'])
    c = cv2.VideoCapture(V % ep); n = int(c.get(cv2.CAP_PROP_FRAME_COUNT)); idx, small, full = [], [], []
    c0 = close + after_close
    i = 0
    while True:
        ok, im = c.read()
        if not ok: break
        if i >= c0 and (i - c0) % step == 0:
            idx.append(i); small.append(cv2.GaussianBlur(cv2.cvtColor(cv2.resize(im, size), cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)); full.append(im)
        i += 1
    return close, n, idx, np.array(small), full

def plate_mask(small):
    """접시는 손에 고정 → 쥔 구간에서 화면의 시간 변화가 작은 영역. 오른쪽 가장자리와 이어진 가장 큰 덩어리."""
    sd = small.std(axis=0); sd8 = np.clip(sd * (255.0 / max(sd.max(), 1e-3)), 0, 255).astype(np.uint8)
    t, _ = cv2.threshold(sd8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = (sd8 <= t).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)); m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    H, W = m.shape; best, bs = 0, 0
    for k in range(1, n):
        x, y, w, h, a = stats[k]
        if x + w >= W - 1 and a > bs: best, bs = k, a          # 오른쪽 가장자리에 닿은 덩어리 중 가장 큰 것
    return (lab == best).astype(np.uint8) if best else np.zeros_like(m), sd8

if __name__ == '__main__':
    eps = [int(a) for a in sys.argv[1:]] or [2, 10, 30]
    tiles = []
    for ep in eps:
        close, n, idx, small, full = hold_frames(ep)
        m, sd = plate_mask(small)
        mid = full[len(full) // 2]; m_full = cv2.resize(m, (640, 480), interpolation=cv2.INTER_NEAREST)
        vis = mid.copy(); vis[m_full > 0] = (0.45 * vis[m_full > 0] + 0.55 * np.array([0, 255, 0])).astype(np.uint8)
        ys, xs = np.where(m_full > 0)
        if len(xs): cv2.rectangle(vis, (int(xs.min()), int(ys.min())), (int(xs.max()), int(ys.max())), (0, 0, 255), 3)
        vis = cv2.resize(vis, (320, 240)); cv2.putText(vis, 'ep%d hold %d fr area %.0f%%' % (ep, len(idx), 100 * m.mean()), (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        tiles.append(vis)
    cols = 4; rows = [np.hstack(tiles[i:i + cols] + [np.zeros_like(tiles[0])] * (cols - len(tiles[i:i + cols]))) for i in range(0, len(tiles), cols)]
    cv2.imwrite(os.environ.get('OUTJPG', '/tmp/mask_sheet.jpg'), np.vstack(rows)); print('saved', len(eps))
