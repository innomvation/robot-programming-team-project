"""OBB 예비 시험용 데이터셋 만들기: 자동 초안이 '전부 성공'(확인필요 없음)인 사진만 쓴다.
사용: python obb_trial_build.py <drafts.json> <dataset_v2> <out_dir>
출력: <out_dir>/<obj>/{train,val,test}/{images,labels}(사진은 심볼릭 링크) + data.yaml
"""
import sys, os, json
drafts, ds, out = [os.path.expanduser(a) for a in sys.argv[1:4]]
NAMES = {'spoon': ['disposable_plastic_spoon', 'spoon_head'], 'chopsticks': ['wrapped_wooden_chopsticks']}
d = json.load(open(drafts)); cnt = {}
for k, v in d.items():
    if not all(s['auto'] and not s['probs'] for s in v['shapes']):
        continue
    obj, sp = v['obj'], v['split']; stem = k.split('/')[-1]
    for sub in ('images', 'labels'):
        os.makedirs(f'{out}/{obj}/{sp}/{sub}', exist_ok=True)
    src = f"{ds}/{obj}/{sp}/images/{stem}.jpg"
    dst = f'{out}/{obj}/{sp}/images/{stem}.jpg'
    if not os.path.exists(dst): os.symlink(src, dst)
    with open(f'{out}/{obj}/{sp}/labels/{stem}.txt', 'w') as f:
        for s in v['shapes']:
            ci = NAMES[obj].index(s['label'])
            xy = [c / (v['W'] if i % 2 == 0 else v['H']) for p in s['points'] for i, c in enumerate(p)]
            f.write(f'{ci} ' + ' '.join(f'{x:.6f}' for x in xy) + '\n')
    cnt[(obj, sp)] = cnt.get((obj, sp), 0) + 1
for obj, names in NAMES.items():
    with open(f'{out}/{obj}/data.yaml', 'w') as f:
        f.write(f'path: {out}/{obj}\ntrain: train/images\nval: val/images\ntest: test/images\nnames:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(names)))
print(cnt)
