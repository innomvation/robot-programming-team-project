#!/usr/bin/env python3
"""기존 접시 학습 세트(ds/plate) 에 쥔 접시 추가분(addon_data) 을 합쳐 **새 폴더**에 만든다. 원본은 수정하지 않는다.

기본은 점검만 한다 (아무것도 안 만듦). 계획을 확인한 뒤 --apply 를 붙이면 만든다.
  python3 merge_addon.py --ds <기존 ds/plate (data.yaml 이 있는 폴더)> --addon ../addon_data            # 점검만
  python3 merge_addon.py --ds <기존 ds/plate> --addon ../addon_data --out <새 폴더> --apply             # 복사본에 합침

하는 일: ① 기존 폴더 전체를 --out 으로 복사 ② addon_data/images,labels 의 train·val 만 같은 이름 폴더에 추가
③ out/data.yaml 의 path 를 out 으로 바꿈 (train·val·test 상대 경로는 그대로) ④ 라벨 캐시(*.cache) 삭제 ⑤ ADDON_MANIFEST.txt 기록.
안 하는 일: 기존 시험(test) 세트 변경, 기존 파일 덮어쓰기 (파일 이름이 겹치면 멈춘다), 클래스 번호 변경 (모두 0).
addon_data/real_check 는 학습에 넣지 않는다 (평가 전용).
"""
import argparse, os, shutil, sys
from collections import Counter
try:
    import yaml
except ImportError:
    sys.exit('PyYAML 이 없습니다 (ultralytics 를 설치하면 같이 설치됩니다)')

IMG = ('.jpg', '.jpeg', '.png', '.bmp')


def entries(v):
    return [] if v is None else (v if isinstance(v, list) else [v])


def label_dir(img_dir):
    s = img_dir.replace(os.sep, '/')
    i = s.rfind('/images/')
    if i < 0 and s.endswith('/images'):
        return s[:-len('images')] + 'labels'
    if i < 0:
        sys.exit('이미지 폴더 경로에 /images/ 가 없어 라벨 폴더를 못 찾음: %s (알려 주세요)' % img_dir)
    return s[:i] + '/labels/' + s[i + len('/images/'):]


def resolve(ds, cfg):
    root = cfg.get('path') or ds
    if not os.path.isabs(root):
        root = os.path.normpath(os.path.join(ds, root))
    if not os.path.isdir(root):          # data.yaml 의 path 가 다른 PC 경로면 yaml 이 있는 폴더를 쓴다
        root = ds
    out = {}
    for sp in ('train', 'val', 'test'):
        dirs = []
        for e in entries(cfg.get(sp)):
            if e.endswith('.txt'):
                sys.exit("%s 가 이미지 목록 파일(.txt) 입니다. 이 스크립트는 폴더 구조만 지원합니다 (알려 주세요): %s" % (sp, e))
            dirs.append(e if os.path.isabs(e) else os.path.normpath(os.path.join(root, e)))
        out[sp] = dirs
    return root, out


def count(img_dirs):
    n = pos = neg = boxes = 0
    cls = Counter()
    for d in img_dirs:
        if not os.path.isdir(d):
            continue
        ld = label_dir(d)
        for f in os.listdir(d):
            if not f.lower().endswith(IMG):
                continue
            n += 1
            lp = os.path.join(ld, os.path.splitext(f)[0] + '.txt')
            lines = [l for l in open(lp).read().splitlines() if l.strip()] if os.path.exists(lp) else []
            if lines:
                pos += 1
            else:
                neg += 1
            for l in lines:
                cls[l.split()[0]] += 1
                boxes += 1
    return n, pos, neg, boxes, cls


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ds', required=True, help='기존 접시 학습 세트 폴더 (data.yaml 이 있는 곳)')
    ap.add_argument('--addon', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'addon_data'))
    ap.add_argument('--out', help='합친 결과를 만들 새 폴더 (없어야 함). 기본: <ds>_held')
    ap.add_argument('--apply', action='store_true', help='실제로 만든다 (없으면 점검만)')
    a = ap.parse_args()
    ds = os.path.abspath(a.ds)
    addon = os.path.abspath(a.addon)
    out = os.path.abspath(a.out or ds.rstrip('/') + '_held')
    yp = os.path.join(ds, 'data.yaml')
    if not os.path.exists(yp):
        sys.exit('data.yaml 이 없음: %s' % yp)
    cfg = yaml.safe_load(open(yp))
    root, dirs = resolve(ds, cfg)
    print('== 기존 세트: %s (names=%s, path 해석=%s)' % (ds, cfg.get('names'), root))
    for sp in ('train', 'val', 'test'):
        if not dirs[sp]:
            print('  %-5s : (data.yaml 에 없음)' % sp)
            continue
        n, pos, neg, boxes, cls = count(dirs[sp])
        print('  %-5s : 이미지 %d (양성 %d / 음성 %d), 박스 %d, 클래스 %s  <- %s' % (sp, n, pos, neg, boxes, dict(cls), dirs[sp]))
    names = cfg.get('names')
    nm = list(names.values()) if isinstance(names, dict) else (names or [])
    if nm != ['white_disposable_plate']:
        print('!! 클래스 이름이 white_disposable_plate 하나가 아님: %s → 추가분(클래스 0)과 맞는지 확인 필요' % nm)

    plan = []
    for sp in ('train', 'val'):
        if len(dirs[sp]) != 1:
            sys.exit('%s 폴더가 %d개: 하나일 때만 지원합니다 (알려 주세요)' % (sp, len(dirs[sp])))
        ai, al = os.path.join(addon, 'images', sp), os.path.join(addon, 'labels', sp)
        files = sorted(f for f in os.listdir(ai) if f.lower().endswith(IMG))
        for f in files:
            if not os.path.exists(os.path.join(al, os.path.splitext(f)[0] + '.txt')):
                sys.exit('라벨 없음: %s/%s' % (sp, f))
        have = {os.path.splitext(x)[0] for x in os.listdir(dirs[sp][0])} if os.path.isdir(dirs[sp][0]) else set()
        clash = [f for f in files if os.path.splitext(f)[0] in have]
        if clash:
            sys.exit('%s: 기존 파일과 이름이 겹침 (덮어쓰지 않고 멈춤): %s ...' % (sp, clash[:5]))
        pos = sum(1 for f in files if open(os.path.join(al, os.path.splitext(f)[0] + '.txt')).read().strip())
        print('== 추가 예정 %-5s : %d 장 (양성 %d / 음성 %d) → %s' % (sp, len(files), pos, len(files) - pos, dirs[sp][0]))
        plan.append((sp, files, ai, al))

    if not a.apply:
        print('\n(점검만 했습니다. 만들려면 --out <새 폴더> --apply)  예정 결과 폴더: %s' % out)
        return
    if os.path.exists(out):
        sys.exit('--out 이 이미 있음: %s (덮어쓰지 않음)' % out)
    print('\n== 복사: %s → %s' % (ds, out))
    shutil.copytree(ds, out)
    for dp, _, fs in os.walk(out):
        for f in fs:
            if f.endswith('.cache'):
                os.remove(os.path.join(dp, f))
    # out 안의 경로로 다시 계산
    cfg2 = yaml.safe_load(open(os.path.join(out, 'data.yaml')))
    cfg2['path'] = out
    yaml.safe_dump(cfg2, open(os.path.join(out, 'data.yaml'), 'w'), allow_unicode=True, sort_keys=False)
    _, d2 = resolve(out, cfg2)
    manifest = []
    for sp, files, ai, al in plan:
        di, dl = d2[sp][0], label_dir(d2[sp][0])
        os.makedirs(di, exist_ok=True)
        os.makedirs(dl, exist_ok=True)
        for f in files:
            st = os.path.splitext(f)[0]
            shutil.copy2(os.path.join(ai, f), os.path.join(di, f))
            shutil.copy2(os.path.join(al, st + '.txt'), os.path.join(dl, st + '.txt'))
            manifest.append('%s\t%s' % (sp, f))
    open(os.path.join(out, 'ADDON_MANIFEST.txt'), 'w').write('\n'.join(manifest) + '\n')
    print('== 완료: %s (추가 %d 장, 목록 ADDON_MANIFEST.txt)' % (out, len(manifest)))
    for sp in ('train', 'val', 'test'):
        if d2[sp]:
            n, pos, neg, boxes, cls = count(d2[sp])
            print('  %-5s : 이미지 %d (양성 %d / 음성 %d), 박스 %d' % (sp, n, pos, neg, boxes))
    print('다음: python3 train_plate_held.py --data %s/data.yaml --start <orig/plate.pt>' % out)


if __name__ == '__main__':
    main()
