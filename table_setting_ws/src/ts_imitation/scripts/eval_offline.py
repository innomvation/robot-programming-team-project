#!/usr/bin/env python3
"""학습한 ACT 정책을 데이터셋에 돌려 시범과 얼마나 다른지 잰다 (팔 없이, 데스크탑 GPU).

10 프레임마다 그 순간의 손목 영상·팔 각도를 넣어 행동 묶음을 예측하고, 사람 시범의 행동과 비교한다.
  바로 다음 동작 오차 = 묶음의 첫 스텝, 1초 앞까지 오차 = 앞 30 스텝 평균 (단위 rad, 관절별 평균 절대 오차)
학습에 안 넣은 시범으로 재야 실력에 가깝다. 실물 성공률을 대신하지는 않는다.
사용: ~/lerobot-venv/bin/python eval_offline.py MODEL DATASET [DATASET ...]
"""
import sys

import numpy as np
import torch

H = 30
NAMES = ['몸통j1', '어깨j2', '팔꿈치j3', '손목j4', '손목회전j5', '그리퍼']


def main():
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    model = sys.argv[1]
    pol = ACTPolicy.from_pretrained(model).to('cuda').eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=model)
    img_key = [k for k in pol.config.input_features if 'image' in k][0]
    for root in sys.argv[2:]:
        ds = LeRobotDataset('local/eval', root=root)
        ep = np.array(ds.hf_dataset['episode_index'])
        acts = np.array(ds.hf_dataset['action'], dtype=np.float32)
        e1, eh = [], []
        for e in np.unique(ep):
            idx = np.where(ep == e)[0]
            for k in range(0, len(idx) - H, 10):
                f = ds[int(idx[k])]
                b = {'observation.state': f['observation.state'][None], img_key: f[img_key][None], 'task': [f['task']]}
                with torch.no_grad():
                    a = post(pol.predict_action_chunk(pre(b))).cpu().numpy()[0]
                e1.append(np.abs(a[0] - acts[idx[k]]))
                eh.append(np.abs(a[:H] - acts[idx[k]:idx[k] + H]).mean(0))
        e1, eh = np.mean(e1, 0), np.mean(eh, 0)
        print('%s (시범 %d개, %d 프레임)' % (root, len(np.unique(ep)), len(ep)))
        print('  바로 다음 동작 오차 :', ' '.join('%s=%.3f' % (n, v) for n, v in zip(NAMES, e1)), '| 평균 %.3f' % e1.mean())
        print('  1초 앞까지 평균 오차:', ' '.join('%s=%.3f' % (n, v) for n, v in zip(NAMES, eh)), '| 평균 %.3f' % eh.mean())


if __name__ == '__main__':
    main()
