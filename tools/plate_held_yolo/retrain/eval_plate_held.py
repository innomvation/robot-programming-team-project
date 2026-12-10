#!/usr/bin/env python3
"""접시 YOLO 평가: 같은 이미지 묶음을 여러 가중치로 재서 나란히 보여 주고 합격 기준을 판정한다.

  python3 eval_plate_held.py --weights ../baseline/white_disposable_plate_wrist_1118.pt <새 best.pt> \
      --addon ../addon_data --data <합친 폴더>/data.yaml [--conf 0.25] [--imgsz 640] [--device 0] [--out 평가결과]

첫 번째 가중치가 기준(11/18 모델)이고, 두 번째부터가 새 모델이다. 판정은 두 번째 가중치를 기준과 비교해서 낸다.
묶음:
  A 기존 시험 세트   data.yaml 의 test (없으면 건너뜀). 양성: 정답 박스와 IoU>=0.5 인 검출이 하나라도 있는 비율. 음성: 검출이 하나라도 있는 비율(오탐).
  B 쥔 접시 검증     addon_data/images/val/held_*  (같은 에피소드가 학습에 없음)
  C LIMO 실물 2장    addon_data/real_check (12/05 어두운 쥠 프레임 2장, 학습에 안 씀)
  D 쥔 컵·젓가락 음성 addon_data val(보류) / train(학습에 쓴 것) 따로. 오탐 비율. val 은 10장뿐이라 거친 참고용
  E 빈 손 사진       addon_data/images/train/negreal_* (학습에 쓴 1장, 참고만)
  F 학습에 쓴 쥔 접시 train held_*·heldDark_*·heldBright_* (학습 적합 확인용)
  G 밝기 변형 쥔 접시  B(검증, 학습에 없는 시범)를 합성으로 밝게: 오프셋 +45 / +90 / +120 (12/05→12/07 실제 변화가 대략 out=1.06*in+95), 배율 x2.0. **참고용, 판정에서 뺌.**
    1차 모델은 이 묶음을 거의 다 맞히는데 실제 12/07 밝은 프레임 (평균 V 159) 은 conf 0.14 로 틀렸다 → 합성 밝기 시험은 이 실패의 대용품이 못 된다.
  H 12/07 밝은 실물 쥠 프레임  addon_data/images/train/realBright_1207_orig.jpg (**학습에 씀**. 일반화 시험이 아니라 "배웠는지"만 확인). 진짜 시험은 재학습 뒤 LIMO 에서 새로 집어 보는 것
검출 기준: 신뢰도 >= --conf (기본 0.25, LIMO 쥠 확인과 같음), IoU >= 0.5. 로봇에 아무 명령도 보내지 않는다.
"""
import argparse, glob, json, os, shutil, sys, tempfile

IMG = ('.jpg', '.jpeg', '.png', '.bmp')


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def read_gt(lp, w, h):
    out = []
    if os.path.exists(lp):
        for l in open(lp).read().splitlines():
            p = l.split()
            if len(p) >= 5:
                cx, cy, bw, bh = [float(x) for x in p[1:5]]
                out.append(((cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h))
    return out


def label_path(img):
    s = img.replace(os.sep, '/')
    i = s.rfind('/images/')
    return os.path.splitext(s[:i] + '/labels/' + s[i + 8:])[0] + '.txt'


def lst(d, prefix=None):
    return sorted(os.path.join(d, f) for f in os.listdir(d) if f.lower().endswith(IMG) and (prefix is None or f.startswith(prefix)))


def test_images(data):
    import yaml
    cfg = yaml.safe_load(open(data))
    root = cfg.get('path') or os.path.dirname(os.path.abspath(data))
    if not os.path.isabs(root) or not os.path.isdir(root):
        root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(data)), root)) if os.path.isdir(os.path.join(os.path.dirname(os.path.abspath(data)), root)) else os.path.dirname(os.path.abspath(data))
    out = []
    for e in ([] if cfg.get('test') is None else (cfg['test'] if isinstance(cfg['test'], list) else [cfg['test']])):
        d = e if os.path.isabs(e) else os.path.normpath(os.path.join(root, e))
        if os.path.isdir(d):
            out += lst(d)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--weights', nargs='+', required=True)
    ap.add_argument('--addon', required=True)
    ap.add_argument('--data', help='합친(또는 기존) 세트 data.yaml: 시험 세트 A 에 씀')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--device', default='0')
    ap.add_argument('--out', default='eval_plate_held')
    a = ap.parse_args()
    from ultralytics import YOLO
    import cv2
    ad = a.addon
    sets = {}
    if a.data:
        t = test_images(a.data)
        if t:
            sets['A 기존 시험 세트'] = t
    sets['B 쥔 접시 검증(val)'] = lst(os.path.join(ad, 'images/val'), 'held_')
    sets['C LIMO 실물 쥔 접시'] = lst(os.path.join(ad, 'real_check/images'))
    sets['D1 쥔 컵·젓가락 음성(val, 보류)'] = [p for p in lst(os.path.join(ad, 'images/val')) if os.path.basename(p).startswith(('negcup_', 'negstick_'))]
    sets['D2 쥔 컵·젓가락 음성(train, 학습에 씀)'] = [p for p in lst(os.path.join(ad, 'images/train')) if os.path.basename(p).startswith(('negcup_', 'negstick_'))]
    sets['E 빈 손 사진(LIMO 12/04, 학습에 씀)'] = lst(os.path.join(ad, 'images/train'), 'negreal_')
    sets['F 학습에 쓴 쥔 접시(train)'] = [p for p in lst(os.path.join(ad, 'images/train')) if os.path.basename(p).startswith(('held_', 'heldDark_', 'heldBright_'))]
    sets['H 12/07 밝은 실물 쥠 프레임(학습에 씀, 참고)'] = [p for p in lst(os.path.join(ad, 'images/train'), 'realBright_1207_orig')]
    tmp = tempfile.mkdtemp(prefix='plate_eval_')
    variants = [('G1 밝기 변형 +45', 'g1', lambda im: im.astype('float32') + 45), ('G2 밝기 변형 +90 (실제 12/07 와 비슷)', 'g2', lambda im: im.astype('float32') + 90),
                ('G3 밝기 변형 +120', 'g3', lambda im: im.astype('float32') + 120), ('G4 밝기 변형 배율 x2.0', 'g4', lambda im: im.astype('float32') * 2.0)]
    for title, d, fn in variants:
        os.makedirs('%s/images/%s' % (tmp, d)); os.makedirs('%s/labels/%s' % (tmp, d))
        for p in lst(os.path.join(ad, 'images/val'), 'held_'):
            im = cv2.imread(p); out = fn(im).clip(0, 255).astype('uint8')
            cv2.imwrite('%s/images/%s/%s' % (tmp, d, os.path.basename(p)), out, [cv2.IMWRITE_JPEG_QUALITY, 95])
            shutil.copy(label_path(p), '%s/labels/%s/%s.txt' % (tmp, d, os.path.splitext(os.path.basename(p))[0]))
        sets[title] = lst('%s/images/%s' % (tmp, d))
    for k in list(sets):
        if not sets[k]:
            print('(건너뜀: %s 이미지 없음)' % k)
            del sets[k]
    gts = {}
    for k, ims in sets.items():
        for p in ims:
            if p not in gts:
                h, w = cv2.imread(p).shape[:2]
                gts[p] = read_gt(label_path(p), w, h)

    res = {}
    for wp in a.weights:
        m = YOLO(wp)
        allp = sorted({p for ims in sets.values() for p in ims})
        det = {}
        for i in range(0, len(allp), 16):
            for p, r in zip(allp[i:i + 16], m.predict(allp[i:i + 16], imgsz=a.imgsz, conf=0.01, device=a.device, verbose=False)):
                det[p] = [(float(b.conf), [float(v) for v in b.xyxy[0]]) for b in r.boxes]
        R = {}
        for k, ims in sets.items():
            hit = tot = fp = ntot = 0
            maxc = []
            for p in ims:
                g = gts[p]
                ds = [d for d in det[p] if d[0] >= a.conf]
                if g:
                    tot += 1
                    hit += any(iou(b, gb) >= 0.5 for _, b in ds for gb in g)
                else:
                    ntot += 1
                    fp += bool(ds)
                maxc.append(max([d[0] for d in det[p]], default=0.0))
            R[k] = dict(pos_total=tot, pos_hit=hit, neg_total=ntot, neg_fp=fp, mean_max_conf=sum(maxc) / len(maxc),
                        per_image={os.path.basename(p): dict(max_conf=round(max([d[0] for d in det[p]], default=0.0), 3),
                                                             best_iou=round(max([iou(b, gb) for _, b in det[p] for gb in gts[p]] or [0.0]), 3) if gts[p] else None)
                                   for p in ims} if k.startswith(('C', 'E', 'H')) else None)
        res[wp] = R

    def cell(r):
        s = []
        if r['pos_total']:
            s.append('검출 %d/%d (%.0f%%)' % (r['pos_hit'], r['pos_total'], 100.0 * r['pos_hit'] / r['pos_total']))
        if r['neg_total']:
            s.append('오탐 %d/%d (%.0f%%)' % (r['neg_fp'], r['neg_total'], 100.0 * r['neg_fp'] / r['neg_total']))
        return ' · '.join(s)

    lines = ['# 접시 YOLO 평가 (신뢰도 >= %.2f, IoU >= 0.5, imgsz %d)' % (a.conf, a.imgsz), '',
             '| 묶음 | ' + ' | '.join(['**기준** ' + os.path.basename(a.weights[0])] + [os.path.basename(w) for w in a.weights[1:]]) + ' |',
             '|---|' + '---|' * len(a.weights)]
    for k in sets:
        lines.append('| %s | ' % k + ' | '.join(cell(res[w][k]) for w in a.weights) + ' |')
    lines += ['', '## LIMO 실물·빈 손 사진 (이미지별 최고 신뢰도 / 정답과 최대 IoU)']
    for k in sets:
        if res[a.weights[0]][k]['per_image']:
            for fn in res[a.weights[0]][k]['per_image']:
                lines.append('- %s %s: ' % (k[0], fn) + ' | '.join('%s conf %.2f IoU %s' % (os.path.basename(w)[:28], res[w][k]['per_image'][fn]['max_conf'], res[w][k]['per_image'][fn]['best_iou']) for w in a.weights))

    if len(a.weights) > 1:
        b, n = res[a.weights[0]], res[a.weights[1]]
        lines += ['', '## 합격 기준 판정 (새 모델 = %s)' % os.path.basename(a.weights[1])]
        ok_all = True

        def row(name, ok, note):
            nonlocal ok_all
            ok_all &= bool(ok)
            lines.append('- [%s] %s — %s' % ('통과' if ok else '미달', name, note))
        ka = next((k for k in sets if k.startswith('A')), None)
        if ka:
            rb, rn = b[ka], n[ka]
            pb, pn = rb['pos_hit'] / max(1, rb['pos_total']), rn['pos_hit'] / max(1, rn['pos_total'])
            row('1. 기존 시험 세트 검출률이 기준에서 2%p 넘게 안 떨어짐', pn >= pb - 0.02, '%.1f%% → %.1f%%' % (100 * pb, 100 * pn))
            fb, fn_ = rb['neg_fp'] / max(1, rb['neg_total']), rn['neg_fp'] / max(1, rn['neg_total'])
            row('2. 기존 시험 세트 오탐률이 기준보다 5%p 넘게 안 늘어남', fn_ <= fb + 0.05, '%.1f%% → %.1f%%' % (100 * fb, 100 * fn_))
        else:
            lines.append('- [판정 못 함] 1·2. 기존 시험 세트가 없어 회귀 확인 안 됨 (--data 에 test 가 있는 data.yaml 필요)')
            ok_all = False
        kb = next(k for k in sets if k.startswith('B'))
        row('3. 쥔 접시 검증 검출률 >= 80%', n[kb]['pos_hit'] / max(1, n[kb]['pos_total']) >= 0.8, '%d/%d (기준 모델 %d/%d)' % (n[kb]['pos_hit'], n[kb]['pos_total'], b[kb]['pos_hit'], b[kb]['pos_total']))
        kc = next(k for k in sets if k.startswith('C'))
        row('4. LIMO 실물 쥔 접시 (12/05 어두운 2장) 모두 검출', n[kc]['pos_hit'] == n[kc]['pos_total'], '%d/%d (기준 모델 %d/%d)' % (n[kc]['pos_hit'], n[kc]['pos_total'], b[kc]['pos_hit'], b[kc]['pos_total']))
        kd = next((k for k in sets if k.startswith('D1')), None)
        if kd:
            row('5. 쥔 컵·젓가락(보류 val) 오탐률 <= 30% (10장 안팎이라 거친 참고)', n[kd]['neg_fp'] / max(1, n[kd]['neg_total']) <= 0.30, '%d/%d (기준 모델 %d/%d)' % (n[kd]['neg_fp'], n[kd]['neg_total'], b[kd]['neg_fp'], b[kd]['neg_total']))
        kg = [k for k in sets if k.startswith('G')]
        if kg:
            lines.append('- [참고, 판정 제외] 합성 밝기 변형 쥔 접시 검출률: ' + ' / '.join('%s %.0f%% (기준 모델 %.0f%%)' % (k.split(' ')[0], 100 * n[k]['pos_hit'] / max(1, n[k]['pos_total']), 100 * b[k]['pos_hit'] / max(1, b[k]['pos_total'])) for k in kg) + ' — 1차 모델도 이미 높아서 실물 밝은 프레임 실패의 대용품이 못 됨')
        kh = next((k for k in sets if k.startswith('H')), None)
        if kh:
            lines.append('- [참고, 판정 제외] 12/07 밝은 실물 프레임 (학습에 씀): 검출 %d/%d (1차 모델은 conf 0.14 로 미검출). 일반화 시험이 아님 — 재학습 뒤 LIMO 에서 새로 집어 확인해야 함' % (n[kh]['pos_hit'], n[kh]['pos_total']))
        lines.append('')
        lines.append('**종합: %s**  (통과여도 "LIMO 에서 접시를 쥔 걸 인식한다"는 뜻이 아님. 실물 확인은 요청자가 LIMO 에서 한다)' % ('모든 기준 통과' if ok_all else '미달 항목 있음 → 설정을 바꿔 재시도하지 말고 이 보고를 요청자에게 먼저 보낼 것'))
    txt = '\n'.join(lines)
    print(txt)
    open(a.out + '.md', 'w').write(txt + '\n')
    json.dump(res, open(a.out + '.json', 'w'), ensure_ascii=False, indent=1)
    print('\n저장: %s.md, %s.json' % (a.out, a.out))


if __name__ == '__main__':
    main()
