#!/usr/bin/env python3
"""정책에게 시뮬 화면이 실물처럼 보이는지: 시험용 시범의 관절값은 그대로 두고 손목 영상만 바꿔 넣어 오프라인 채점.
(~/lerobot_runs/x1117_rl/eval_held.py 와 같은 채점: h30 = 5 프레임마다 묶음 예측, 앞 30 스텝 팔 5관절 평균 절대 오차 rad,
 close_off = 예측 첫 행동 그리퍼가 0.2 아래로 처음 내려간 프레임 - 시범이 닫은 프레임)
usage (lerobot-venv): eval_frames.py OUT.jsonl MODEL DATASET FRAMES_DIR|- [TASK] [LABEL]
  FRAMES_DIR = 0000.jpg ... (데이터셋 전체 index 순서, 640x480). '-' = 데이터셋 영상 그대로."""
import json
import sys

import numpy as np
import torch
from PIL import Image

from lerobot.configs.policies import PreTrainedConfig
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.factory import get_policy_class, make_pre_post_processors

out, model, root, fdir = sys.argv[1:5]
task = sys.argv[5] if len(sys.argv) > 5 else 'pick up the paper cup'
label = sys.argv[6] if len(sys.argv) > 6 else fdir
cfg = PreTrainedConfig.from_pretrained(model)
pol = get_policy_class(cfg.type).from_pretrained(model).to('cuda').eval()
pre, post = make_pre_post_processors(pol.config, pretrained_path=model)
pik = [k for k in pol.config.input_features if 'image' in k]
if cfg.type == 'smolvla':
    pik = ['observation.images.camera1']
ds = LeRobotDataset('local/x', root=root)
dik = [k for k in ds.meta.features if 'image' in k][0]
H, STRIDE, THR = 30, 5, 0.2
S = torch.tensor(np.stack(ds.hf_dataset['observation.state']))
A = np.stack(ds.hf_dataset['action'])
cache = {}


def img(i):
    if fdir == '-':
        return ds[i][dik]
    a = np.asarray(Image.open('%s/%04d.jpg' % (fdir, i)).convert('RGB'), np.float32) / 255
    return torch.from_numpy(a).permute(2, 0, 1)


def pred(i):
    if i not in cache:
        b = {'observation.state': S[i][None].float(), 'task': [task]}
        im = img(i)[None]
        for k in pik:
            b[k] = im
        with torch.no_grad():
            pol.reset()
            cache[i] = post(pol.predict_action_chunk(pre(b)))[0].cpu().numpy()
    return cache[i]


E = {'arm': [], 'grip': [], 'near': [], 'far': []}
close_off = []
for e in range(ds.num_episodes):
    a, b = int(ds.meta.episodes['dataset_from_index'][e]), int(ds.meta.episodes['dataset_to_index'][e])
    act = A[a:b]
    n = b - a
    c0 = np.where(act[:, 5] < THR)[0]
    c0 = int(c0[0]) if len(c0) else n
    for t in range(0, n - H, STRIDE):
        p = pred(a + t)[:H]
        E['arm'].append(np.abs(p[:, :5] - act[t:t + H, :5]).mean())
        E['near' if c0 - 60 <= t <= c0 + 20 else 'far'].append(E['arm'][-1])   # 컵 가까이(닫기 2초 전~0.7초 뒤) / 나머지(이동·돌아옴)
        E['grip'].append(np.abs(p[:, 5] - act[t:t + H, 5]).mean())
    c = np.where(act[:, 5] < THR)[0]
    if len(c):
        c = int(c[0])
        pc = None
        for t in range(max(0, c - 90), min(n, c + 90)):
            if pred(a + t)[0, 5] < THR:
                pc = t
                break
        close_off.append(None if pc is None else pc - c)
r = {'label': label, 'model': model, 'frames': fdir, 'n': len(E['arm']), 'h30': float(np.mean(E['arm'])),
     'grip30': float(np.mean(E['grip'])), 'h30_near': float(np.mean(E['near'])), 'h30_far': float(np.mean(E['far'])), 'close_off': close_off}
print(json.dumps(r))
with open(out, 'a') as f:
    f.write(json.dumps(r) + '\n')
