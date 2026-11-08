#!/usr/bin/env python3
"""모방학습 시범 rosbag(mcap, record_demo.sh) -> LeRobot 데이터셋 (ACT 학습용).

한 시범 = 한 에피소드. 시간 기준 = 손목 카메라 프레임(30 fps). 각 프레임마다 가장 가까운 시각의
  observation.state = 팔로워 실제 각도 (/arm_controller/controller_state feedback) [joint1..5, gripper]
  action            = 리더 명령 (/leader/joint_trajectory, 팔로워 목표) [joint1..5, gripper]
  observation.images.wrist = 손목 카메라 JPEG
움직이지 않는 앞뒤 구간은 자른다(팔로워가 0.002 rad 넘게 움직인 처음·끝에서 PAD 초 여유).
사용: ~/lerobot-venv/bin/python bags_to_lerobot.py ~/demos_raw ~/lerobot_data/omx_cup  [--task "..."]
"""
import argparse
import io
import shutil
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
FPS = 30
PAD = 1.0


def read_bag(path, ts):
    img_t, imgs, st_t, st, ac_t, ac = [], [], [], [], [], []
    with Reader(Path(path)) as r:
        for c in r.connections:
            if c.msgtype not in ts.types:
                ts.register(get_types_from_msg(c.msgdef.data, c.msgtype))
        for con, t, raw in r.messages():
            m = ts.deserialize_cdr(raw, con.msgtype)
            if con.topic == '/wrist_cam/image/compressed':
                img_t.append(t * 1e-9); imgs.append(bytes(m.data))
            elif con.topic == '/arm_controller/controller_state':
                d = dict(zip(m.joint_names, m.feedback.positions))
                st_t.append(t * 1e-9); st.append([d[j] for j in JOINTS])
            elif con.topic == '/leader/joint_trajectory' and m.points:
                d = dict(zip(m.joint_names, m.points[0].positions))
                ac_t.append(t * 1e-9); ac.append([d[j] for j in JOINTS])
    return np.array(img_t), imgs, np.array(st_t), np.array(st, np.float32), np.array(ac_t), np.array(ac, np.float32)


def nearest(t_src, t_query):
    i = np.clip(np.searchsorted(t_src, t_query), 1, len(t_src) - 1)
    return np.where(t_query - t_src[i - 1] < t_src[i] - t_query, i - 1, i)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags')
    ap.add_argument('out')
    ap.add_argument('--task', default='pick up the paper cup')
    ap.add_argument('--repo-id', default='local/omx_cup')
    a = ap.parse_args()
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ts = get_typestore(Stores.ROS2_JAZZY)
    bags = sorted(p for p in Path(a.bags).expanduser().iterdir() if p.is_dir() and list(p.glob('*.mcap')))
    out = Path(a.out).expanduser()
    if out.exists():
        shutil.rmtree(out)
    h, w = np.array(Image.open(io.BytesIO(read_bag(bags[0], ts)[1][0]))).shape[:2]
    feats = {
        'observation.images.wrist': {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
    }
    ds = LeRobotDataset.create(a.repo_id, FPS, feats, root=out, robot_type='omx_f', use_videos=True)
    for b in bags:
        it, imgs, stt, st, act, ac = read_bag(b, ts)
        mv = np.where(np.abs(np.diff(st, axis=0)).max(1) > 0.002)[0]
        t0, t1 = stt[mv[0]] - PAD, stt[mv[-1]] + PAD
        grid = np.arange(max(t0, it[0], act[0]), min(t1, it[-1], act[-1]), 1.0 / FPS)
        ii, si, ai = nearest(it, grid), nearest(stt, grid), nearest(act, grid)
        for k in range(len(grid)):
            ds.add_frame({'observation.images.wrist': np.array(Image.open(io.BytesIO(imgs[ii[k]])).convert('RGB')),
                          'observation.state': st[si[k]], 'action': ac[ai[k]], 'task': a.task})
        ds.save_episode()
        print('%s: %d frames (%.1f s), gripper min %.2f' % (b.name, len(grid), len(grid) / FPS, st[si, 5].min()), flush=True)
    ds.finalize()
    print('saved', out)


if __name__ == '__main__':
    main()
