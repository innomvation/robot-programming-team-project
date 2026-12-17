#!/usr/bin/env python3
"""모방학습 시범 rosbag(mcap, record_demo.sh) -> LeRobot 데이터셋 (ACT 학습용).

한 시범 = 한 에피소드. 시간 기준 = 손목 카메라 프레임(30 fps). 각 프레임마다 가장 가까운 시각의
  observation.state = 팔로워 실제 각도 (/arm_controller/controller_state feedback) [joint1..5, gripper]
  action            = 리더 명령 (/leader/joint_trajectory, 팔로워 목표) [joint1..5, gripper]
  observation.images.wrist = 손목 카메라 JPEG
움직이지 않는 앞뒤 구간은 자른다(팔로워가 0.002 rad 넘게 움직인 처음·끝에서 PAD 초 여유).
입력을 먼저 모두 검사하고(토픽 누락·움직임 없음·겹치는 시간 없음), 문제가 있으면 아무것도 쓰지 않고 끝낸다.
출력 폴더가 이미 있으면 --overwrite 를 줄 때만 지운다.
사용: ~/lerobot-venv/bin/python bags_to_lerobot.py ~/demos_raw ~/lerobot_data/omx_cup  [--overwrite] [--skip-bad] [--task "..."]
"""
import argparse
import io
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
FPS = 30
PAD = 1.0


def read_bag(path, ts, keep_images=True):
    img_t, imgs, st_t, st, ac_t, ac = [], [], [], [], [], []
    with Reader(Path(path)) as r:
        for c in r.connections:
            if c.msgtype not in ts.types:
                ts.register(get_types_from_msg(c.msgdef.data, c.msgtype))
        for con, t, raw in r.messages():
            m = ts.deserialize_cdr(raw, con.msgtype)
            if con.topic == '/wrist_cam/image/compressed':
                img_t.append(t * 1e-9)
                if keep_images or not imgs:
                    imgs.append(bytes(m.data))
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


def plan(it, stt, st, act):
    """시범 하나에서 쓸 30 fps 시각 목록. 못 쓰면 (None, 이유)."""
    for name, arr in (('손목 영상', it), ('팔로워 각도', stt), ('리더 명령', act)):
        if len(arr) < 2:
            return None, '%s 없음 (%d개)' % (name, len(arr))
    mv = np.where(np.abs(np.diff(st, axis=0)).max(1) > 0.002)[0]
    if len(mv) == 0:
        return None, '팔이 움직이지 않음'
    t0, t1 = stt[mv[0]] - PAD, stt[mv[-1]] + PAD
    grid = np.arange(max(t0, it[0], act[0]), min(t1, it[-1], act[-1]), 1.0 / FPS)
    if len(grid) < FPS:
        return None, '세 토픽이 겹치는 시간이 1 s 미만 (%d 프레임)' % len(grid)
    return grid, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags')
    ap.add_argument('out')
    ap.add_argument('--task', default='pick up the paper cup')
    ap.add_argument('--repo-id', default='local/omx_cup')
    ap.add_argument('--overwrite', action='store_true', help='출력 폴더가 있으면 지우고 새로 만든다')
    ap.add_argument('--skip-bad', action='store_true', help='못 쓰는 시범은 빼고 나머지만 변환')
    a = ap.parse_args()
    out = Path(a.out).expanduser()
    if out.exists() and not a.overwrite:
        sys.exit('STOP: %s 가 이미 있음. 지우고 새로 만들려면 --overwrite' % out)
    src = Path(a.bags).expanduser()
    bags = sorted(p for p in src.iterdir() if p.is_dir() and list(p.glob('*.mcap'))) if src.is_dir() else []
    if not bags:
        sys.exit('STOP: %s 안에 시범(mcap 폴더)이 없음' % src)
    ts = get_typestore(Stores.ROS2_JAZZY)
    # 1차: 영상 없이 시각·각도만 읽어 전부 검사 (출력은 아직 건드리지 않는다)
    good, bad, h, w = [], [], None, None
    for b in bags:
        try:
            it, imgs, stt, st, act, _ = read_bag(b, ts, keep_images=False)
            grid, why = plan(it, stt, st, act)
        except Exception as e:
            grid, why = None, '읽기 실패: %s' % e
        if grid is None:
            bad.append(b.name)
            print('BAD %s: %s' % (b.name, why), flush=True)
            continue
        good.append(b)
        if h is None:
            h, w = np.array(Image.open(io.BytesIO(imgs[0]))).shape[:2]
    if bad and not a.skip_bad:
        sys.exit('STOP: 못 쓰는 시범 %d개 %s. 빼고 하려면 --skip-bad (출력은 그대로)' % (len(bad), bad))
    if not good:
        sys.exit('STOP: 쓸 수 있는 시범이 없음')
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    if out.exists():
        shutil.rmtree(out)
    feats = {
        'observation.images.wrist': {'dtype': 'video', 'shape': (h, w, 3), 'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (6,), 'names': JOINTS},
    }
    ds = LeRobotDataset.create(a.repo_id, FPS, feats, root=out, robot_type='omx_f', use_videos=True)
    for b in good:
        it, imgs, stt, st, act, ac = read_bag(b, ts)
        grid, _ = plan(it, stt, st, act)
        ii, si, ai = nearest(it, grid), nearest(stt, grid), nearest(act, grid)
        for k in range(len(grid)):
            ds.add_frame({'observation.images.wrist': np.array(Image.open(io.BytesIO(imgs[ii[k]])).convert('RGB')),
                          'observation.state': st[si[k]], 'action': ac[ai[k]], 'task': a.task})
        ds.save_episode()
        print('%s: %d frames (%.1f s), gripper min %.2f' % (b.name, len(grid), len(grid) / FPS, st[si, 5].min()), flush=True)
    ds.finalize()
    print('saved %s (%d 시범%s)' % (out, len(good), ', 뺀 것 %s' % bad if bad else ''))


if __name__ == '__main__':
    main()
