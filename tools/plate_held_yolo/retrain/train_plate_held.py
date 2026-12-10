#!/usr/bin/env python3
"""접시 YOLO 재학습: 11/18 학습과 같은 조건(baseline/train_args_1118.json)으로 합친 세트를 학습한다.

  python3 train_plate_held.py --data <합친 폴더>/data.yaml --start <11/18 에 시작점으로 쓴 orig/plate.pt> [--device 0]

--start 는 11/18 학습의 시작 가중치 (기록: 'orig/plate.pt' = 사용자의 원래 접시 탐지 모델) 이다. 같은 조건에서 **추가 데이터만 다르게** 해야
11/18 모델과 공정하게 비교된다. 설정을 바꾸지 말고, 바꿔야 한다면 --set 으로 명시해서 보고에 적는다 (예: --set lr0=0.0002).
이 스크립트는 로봇에 아무 명령도 보내지 않는다.
"""
import argparse, json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))


def conv(v):
    for t in (int, float):
        try:
            return t(v)
        except ValueError:
            pass
    return {'true': True, 'false': False, 'none': None}.get(v.lower(), v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True, help='합친 세트의 data.yaml')
    ap.add_argument('--start', required=True, help='시작 가중치 (11/18 은 orig/plate.pt)')
    ap.add_argument('--project', default=os.path.join(os.getcwd(), 'runs'))
    ap.add_argument('--name', default='plate_held_1205')
    ap.add_argument('--device', default='0')
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--set', action='append', default=[], metavar='키=값', help='11/18 설정을 바꿀 때만. 바꾼 것은 보고에 적는다')
    ap.add_argument('--dry-run', action='store_true', help='설정만 출력하고 학습하지 않음')
    a = ap.parse_args()
    ta = json.load(open(os.path.join(HERE, '..', 'baseline', 'train_args_1118.json')))
    args = dict(ta['args'])
    for kv in a.set:
        k, v = kv.split('=', 1)
        print('!! 11/18 설정 변경: %s: %s → %s' % (k, args.get(k, '(기본값)'), conv(v)))
        args[k] = conv(v)
    kw = dict(data=os.path.abspath(a.data), project=a.project, name=a.name, device=a.device, workers=a.workers,
              exist_ok=False, plots=False, verbose=False, **args)
    print('시작 가중치:', a.start, '(11/18 기록:', ta['start_weights'], ')')
    print('학습 설정:', json.dumps(kw, ensure_ascii=False, sort_keys=True))
    if a.dry_run:
        return
    if not os.path.exists(a.start):
        sys.exit('시작 가중치가 없음: %s' % a.start)
    from ultralytics import YOLO
    import ultralytics
    print('ultralytics', ultralytics.__version__, '(11/18 은 8.4.215)')
    m = YOLO(a.start)
    m.train(**kw)
    print('끝. 가중치: %s/%s/weights/best.pt (last.pt 도 있음)' % (a.project, a.name))


if __name__ == '__main__':
    main()
