#!/usr/bin/env python3
"""ACT pretrained_model 폴더가 새 환경(예: Ubuntu)에서 로드·추론되는지 확인한다.

로봇이나 카메라를 쓰지 않는다. 가짜 입력(회색 영상, 0 관절값)으로 한 번 추론해서
입력 키, 출력 모양, 값 범위를 출력할 뿐이다. 모델 성능을 검증하는 스크립트가 아니다.

사용:
    python3 check_act_model.py <pretrained_model 폴더> [--device cpu|cuda]
"""
import argparse
import time

import torch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model', help='config.json이 있는 pretrained_model 폴더')
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    a = ap.parse_args()

    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    pol = ACTPolicy.from_pretrained(a.model).to(a.device).eval()
    pre, post = make_pre_post_processors(
        pol.config, pretrained_path=a.model,
        preprocessor_overrides={'device_processor': {'device': a.device}})

    print('device       :', a.device)
    print('입력 특징    :', {k: tuple(v.shape) for k, v in pol.config.input_features.items()})
    print('출력 특징    :', {k: tuple(v.shape) for k, v in pol.config.output_features.items()})
    print('chunk_size   :', pol.config.chunk_size)

    img_key = [k for k in pol.config.input_features if 'image' in k][0]
    c, h, w = pol.config.input_features[img_key].shape
    batch = {
        'observation.state': torch.zeros(1, 6),
        img_key: torch.full((1, c, h, w), 0.5),
        'task': [''],
    }
    pol.reset()
    t = time.time()
    with torch.no_grad():
        act = post(pol.predict_action_chunk(pre(batch)))
    ms = (time.time() - t) * 1000
    print('추론 결과    : shape=%s, 시간=%.0f ms (첫 호출 포함)' % (tuple(act.shape), ms))
    print('값 범위(rad) : %.3f ~ %.3f' % (act.min().item(), act.max().item()))
    print('이 값은 가짜 입력의 결과이므로 로봇에 보내면 안 된다.')


if __name__ == '__main__':
    main()
