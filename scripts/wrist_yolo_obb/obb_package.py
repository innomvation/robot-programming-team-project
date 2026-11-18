"""OBB 초안 → X-AnyLabeling 검수 묶음 (rotation 도형, direction = 라디안).

사용: python obb_package.py <drafts.json> <out_dir> [묶음 수=4]
묶음 순서: 확인필요 사진 먼저, 그 안에서 시험 → 검증 → 학습.
"""
import sys, os, json, math, shutil, csv, zipfile

d = json.load(open(sys.argv[1])); out = sys.argv[2]
nb = int(sys.argv[3]) if len(sys.argv) > 3 else 4
CLS = {'spoon': ['disposable_plastic_spoon', 'spoon_head'], 'chopsticks': ['wrapped_wooden_chopsticks']}
PFX = {'spoon': '1_spoon', 'chopsticks': '2_chopsticks'}
SPO = {'test': 0, 'val': 1, 'train': 2}
os.makedirs(out, exist_ok=True)
rows = []


def direction(p):  # X-AnyLabeling calculate_rotation_theta 와 같은 정의
    a = math.atan2(p[1][1] - p[0][1], p[1][0] - p[0][0])
    return a + 2 * math.pi if a < 0 else a


for obj in CLS:
    items = [(k, v) for k, v in d.items() if v['obj'] == obj]
    flagged = lambda v: any(s['probs'] for s in v['shapes'])
    items.sort(key=lambda kv: (not flagged(kv[1]), SPO[kv[1]['split']], kv[0]))
    per = math.ceil(len(items) / nb)
    for b in range(nb):
        name = f'{PFX[obj]}_{b + 1}'; bd = f'{out}/{name}'
        os.makedirs(f'{bd}/images', exist_ok=True)
        open(f'{bd}/classes.txt', 'w').write('\n'.join(CLS[obj]) + '\n')
        for k, v in items[b * per:(b + 1) * per]:
            fn = os.path.basename(v['image']); stem = fn[:-4]
            shutil.copy2(v['image'], f'{bd}/images/{fn}')
            shapes = []
            for s in v['shapes']:
                shapes.append(dict(label=s['label'], points=s['points'], group_id=None,
                                   description=('확인필요: ' + ', '.join(s['probs'])) if s['probs'] else '',
                                   difficult=bool(s['probs']), shape_type='rotation', flags={}, attributes={},
                                   kie_linking=[], direction=direction(s['points'])))
            reasons = sorted({p for s in v['shapes'] for p in s['probs']})
            js = dict(version='4.3.3', flags={'확인필요': bool(reasons)}, checked=False, shapes=shapes,
                      imagePath=fn, imageData=None, imageHeight=v['H'], imageWidth=v['W'])
            json.dump(js, open(f'{bd}/images/{stem}.json', 'w'), ensure_ascii=False, indent=1)
            rows.append([name, obj, fn, v['split'], len(v['hbb']),
                         sum(s['auto'] and s['label'] != 'spoon_head' for s in v['shapes']),
                         sum(s['label'] == 'spoon_head' for s in v['shapes']),
                         '예' if reasons else '', ' / '.join(reasons)])
        zp = f'{bd}.zip'
        with zipfile.ZipFile(zp, 'w', zipfile.ZIP_DEFLATED) as z:
            for root, _, fs in os.walk(bd):
                for f in sorted(fs):
                    z.write(os.path.join(root, f), os.path.relpath(os.path.join(root, f), out))
        print(name, len(os.listdir(f'{bd}/images')) // 2, f'{os.path.getsize(zp) / 1e6:.1f} MB')

with open(f'{out}/목록.csv', 'w', newline='', encoding='utf-8-sig') as f:
    w = csv.writer(f)
    w.writerow(['묶음', '물건', '파일', '분할', '원래상자', '자동OBB', 'spoon_head초안', '확인필요', '이유'])
    w.writerows(rows)
with open(f'{out}/classes.txt', 'w') as f:
    f.write('# 숟가락 묶음(1_spoon_*)\ndisposable_plastic_spoon\nspoon_head\n# 젓가락 묶음(2_chopsticks_*)\nwrapped_wooden_chopsticks\n')
