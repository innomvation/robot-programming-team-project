#!/usr/bin/env python3
"""LeRobot v2.1 데이터셋(팀원이 LeRobot 녹화 도구로 찍은 것)에서 쓸 시범만 골라 새 데이터셋(v3.0)으로 만든다.

- 영상 키를 observation.images.wrist 로 바꾼다 (bags_to_lerobot.py 결과와 같은 이름)
- 움직이지 않는 앞뒤는 자른다 (팔이 한 프레임에 0.01 rad 넘게 움직인 처음·끝에서 PAD 초 여유)
- 원본은 건드리지 않는다. 출력 폴더가 이미 있으면 --overwrite 를 줄 때만 지운다
- --cut pick: 집기 전용으로 자른다. 그리퍼를 벌렸다가(>0.8) 닫은(<0.52) 뒤 다시 벌리기(>0.6) 전까지를
  "쥔 구간"으로 보고, 그 안에서 어깨(joint2)가 가장 많이 들린 높이에 처음 닿은 프레임 + HOLD 초에서 끝낸다.
  (11/9 시범: 쥠 -> 들어 올려 잠깐 멈춤 -> 다시 내려 놓음. 들어 올려 멈춘 곳이 끝이 된다)
사용: ~/lerobot-venv/bin/python lerobot_v21_select.py SRC OUT --episodes 3,5-14,16-27 [--cut pick] [--overwrite] [--task "..."]
"""
import argparse
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np
import pandas as pd

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
PAD = 1.0
HOLD = 0.5       # s. --cut pick: 들어 올린 뒤 이만큼 더 들고 있다가 끝
MOVE = 0.01      # rad/프레임. 이보다 크게 움직인 프레임을 "움직임"으로 본다 (서 있을 때 떨림은 0.002~0.005)


def parse_eps(s):
    out = []
    for part in s.split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


def pick_end(st, fps):
    """집기 전용으로 자를 끝 프레임. 못 찾으면 (None, 이유)."""
    gr, j2 = st[:, 5], st[:, 1]
    op = np.where(gr > 0.8)[0]
    if len(op) == 0:
        return None, '그리퍼를 벌린 적 없음'
    cl = np.where(gr[op[0]:] < 0.52)[0]
    if len(cl) == 0:
        return None, '벌린 뒤 닫은 적 없음'
    cl = op[0] + cl[0]
    re = np.where(gr[cl:] > 0.6)[0]
    re = cl + re[0] if len(re) else len(gr)
    if re - cl < fps:
        return None, '쥔 구간이 1 s 미만 (%d 프레임)' % (re - cl)
    top = j2[cl:re].min()
    if j2[cl] - top < 0.15:
        return None, '쥔 뒤 들어 올리지 않음 (어깨 %.2f rad)' % (j2[cl] - top)
    apex = cl + np.where(j2[cl:re] < top + 0.03)[0][0]
    return min(apex + int(HOLD * fps), re - 1), None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('--episodes', required=True, help='예: 3,5-14,16-27')
    ap.add_argument('--task', default='pick up the paper cup')
    ap.add_argument('--repo-id', default='local/omx_cup')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--cut', choices=['pick'], help='pick: 컵을 쥐고 들어 올려 멈춘 곳까지만')
    a = ap.parse_args()
    src, out = Path(a.src).expanduser(), Path(a.out).expanduser()
    if out.exists() and not a.overwrite:
        sys.exit('STOP: %s 가 이미 있음. 지우고 새로 만들려면 --overwrite' % out)
    info = json.loads((src / 'meta' / 'info.json').read_text())
    fps = info['fps']
    img_keys = [k for k, v in info['features'].items() if v['dtype'] == 'video']
    if len(img_keys) != 1:
        sys.exit('STOP: 영상 키가 하나가 아님 %s' % img_keys)
    eps = parse_eps(a.episodes)
    # 1차: 파일이 다 있는지, 영상·표 길이가 맞는지 먼저 검사
    plan = []
    for e in eps:
        pq = next(iter(src.glob('data/*/episode_%06d.parquet' % e)), None)
        vid = next(iter(src.glob('videos/*/%s/episode_%06d.mp4' % (img_keys[0], e))), None)
        if pq is None or vid is None:
            sys.exit('STOP: ep%d 파일 없음 (parquet %s, 영상 %s)' % (e, pq, vid))
        g = pd.read_parquet(pq)
        st = np.stack(g['observation.state']).astype(np.float32)
        ac = np.stack(g['action']).astype(np.float32)
        cap = cv2.VideoCapture(str(vid))
        nv = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        h, w = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)), int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        cap.release()
        if abs(nv - len(g)) > 1:
            sys.exit('STOP: ep%d 영상 %d 프레임, 표 %d 줄로 다름' % (e, nv, len(g)))
        mv = np.where(np.abs(np.diff(st[:, :5], axis=0)).max(1) > MOVE)[0]
        if len(mv) == 0:
            sys.exit('STOP: ep%d 팔이 움직이지 않음' % e)
        i0, i1 = max(0, mv[0] - int(PAD * fps)), min(min(nv, len(g)), mv[-1] + int(PAD * fps) + 1)
        if a.cut == 'pick':
            end, why = pick_end(st, fps)
            if end is None:
                sys.exit('STOP: ep%d %s' % (e, why))
            i1 = min(i1, end + 1)
        plan.append((e, vid, st, ac, i0, i1, (h, w)))
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    if out.exists():
        shutil.rmtree(out)
    h, w = plan[0][6]
    feats = {
        'observation.images.wrist': {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
    }
    ds = LeRobotDataset.create(a.repo_id, fps, feats, root=out, robot_type=info.get('robot_type', 'omx_f'), use_videos=True)
    for e, vid, st, ac, i0, i1, _ in plan:
        cap = cv2.VideoCapture(str(vid))
        k = 0
        while k < i1:
            ok, bgr = cap.read()
            if not ok:
                break
            if k >= i0:
                ds.add_frame({'observation.images.wrist': cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),
                              'observation.state': st[k], 'action': ac[k], 'task': a.task})
            k += 1
        cap.release()
        ds.save_episode()
        print('ep%02d: %d~%d (%d 프레임, %.1f s)' % (e, i0, k, k - i0, (k - i0) / fps), flush=True)
    ds.finalize()
    print('saved %s (%d 시범)' % (out, len(plan)))


if __name__ == '__main__':
    main()
