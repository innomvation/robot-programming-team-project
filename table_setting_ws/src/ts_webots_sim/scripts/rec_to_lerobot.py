#!/usr/bin/env python3
"""팔 데몬 녹화 폴더(arm_recorder.py: frames/*.jpg + rows.jsonl + meta.json) 들을 LeRobot v2.1 데이터셋 하나로 (새로 만들거나 뒤에 붙임).

데스크탑에서: ~/lerobot-venv/bin/python scripts/rec_to_lerobot.py OUT_DATASET REC_DIR [REC_DIR ...] [--camera wrist]
  - data/chunk-000/episode_%06d.parquet: observation.state(6, follower), action(6, 보낸 follower 명령), timestamp, frame_index,
    episode_index, index, task_index
  - videos/chunk-000/observation.images.<camera>/episode_%06d.mp4 (ffmpeg libx264 yuv420p, 녹화 fps)
  - meta/info.json, episodes.jsonl, tasks.jsonl, episodes_stats.jsonl (11/16 omx_f 데이터셋과 같은 모양)
녹화 폴더 가져오기 (LIMO 가 켜져 있을 때): docker cp open_manipulator:/tmp/armd_rec ~/armd_rec (LIMO) → scp/tailscale 로 데스크탑.
pandas, pyarrow, numpy, PIL 과 ffmpeg 가 필요하다.
"""
import argparse
import glob
import json
import os
import subprocess

import numpy as np
import pandas as pd

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


def stats(a):
    a = np.asarray(a, dtype=np.float64)
    if a.ndim == 1:
        a = a[:, None]
    return {'min': a.min(0).tolist(), 'max': a.max(0).tolist(), 'mean': a.mean(0).tolist(), 'std': a.std(0).tolist(),
            'count': [len(a)]}


def image_stats(files, k=100):
    from PIL import Image
    pick = files[::max(1, len(files) // k)]
    px = np.stack([np.asarray(Image.open(f).convert('RGB'), dtype=np.float64) / 255.0 for f in pick])   # n,h,w,3
    per = px.reshape(-1, 3)
    shape = lambda v: [[[float(x)]] for x in v]  # noqa: E731  (3,1,1) 모양
    return {'min': shape(per.min(0)), 'max': shape(per.max(0)), 'mean': shape(per.mean(0)), 'std': shape(per.std(0)),
            'count': [len(pick)]}


def info_json(fps, cam, h, w, n_ep, n_frames, n_tasks):
    feat = {
        'timestamp': {'dtype': 'float32', 'shape': [1], 'names': None},
        'frame_index': {'dtype': 'int64', 'shape': [1], 'names': None},
        'episode_index': {'dtype': 'int64', 'shape': [1], 'names': None},
        'index': {'dtype': 'int64', 'shape': [1], 'names': None},
        'task_index': {'dtype': 'int64', 'shape': [1], 'names': None},
        'observation.images.' + cam: {'dtype': 'video', 'names': ['height', 'width', 'channels'], 'shape': [h, w, 3],
                                      'info': {'video.height': h, 'video.width': w, 'video.channels': 3, 'video.codec': 'libx264',
                                               'video.pix_fmt': 'yuv420p', 'video.fps': fps, 'video.is_depth_map': False,
                                               'has_audio': False}},
        'observation.state': {'dtype': 'float32', 'names': NAMES, 'shape': [6]},
        'action': {'dtype': 'float32', 'names': NAMES, 'shape': [6]},
    }
    return {'codebase_version': 'v2.1', 'robot_type': 'omx_f', 'total_episodes': n_ep, 'total_frames': n_frames,
            'total_tasks': n_tasks, 'total_videos': n_ep, 'total_chunks': 1, 'chunks_size': 1000, 'fps': fps,
            'splits': {'train': '0:%d' % n_ep},
            'data_path': 'data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet',
            'video_path': 'videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4', 'features': feat}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('recs', nargs='+')
    ap.add_argument('--camera', default='wrist')
    a = ap.parse_args()
    out, cam = os.path.abspath(a.out), a.camera
    meta_dir = os.path.join(out, 'meta')
    os.makedirs(meta_dir, exist_ok=True)
    os.makedirs(os.path.join(out, 'data', 'chunk-000'), exist_ok=True)
    vdir = os.path.join(out, 'videos', 'chunk-000', 'observation.images.' + cam)
    os.makedirs(vdir, exist_ok=True)
    info_p = os.path.join(meta_dir, 'info.json')
    old = json.load(open(info_p)) if os.path.exists(info_p) else None
    tasks = [json.loads(x)['task'] for x in open(os.path.join(meta_dir, 'tasks.jsonl'))] if old else []
    ep0 = old['total_episodes'] if old else 0
    idx0 = old['total_frames'] if old else 0
    fps = old['fps'] if old else None
    hw = None
    for k, rec in enumerate(a.recs):
        m = json.load(open(os.path.join(rec, 'meta.json')))
        rows = [json.loads(x) for x in open(os.path.join(rec, 'rows.jsonl')) if x.strip()]
        if not rows:
            print('건너뜀 (빈 녹화): %s' % rec)
            continue
        f_fps = int(round(m['fps']))
        if fps is None:
            fps = f_fps
        if f_fps != fps:
            raise SystemExit('fps 가 다름: %s %d vs %d' % (rec, f_fps, fps))
        task = m.get('task') or 'pick up the object'
        if task not in tasks:
            tasks.append(task)
        ep = ep0 + k
        n = len(rows)
        st = np.array([r['state'] for r in rows], dtype=np.float32)
        ac = np.array([r['action'] for r in rows], dtype=np.float32)
        ts = np.arange(n, dtype=np.float32) / fps     # 녹화가 rec_fps 로 고르게 찍으므로 프레임 번호 기준 (LeRobot 의 timestamp 규칙)
        df = pd.DataFrame({'observation.state': list(st), 'action': list(ac), 'timestamp': ts,
                           'frame_index': np.arange(n, dtype=np.int64), 'episode_index': np.full(n, ep, dtype=np.int64),
                           'index': np.arange(idx0, idx0 + n, dtype=np.int64),
                           'task_index': np.full(n, tasks.index(task), dtype=np.int64)})
        df.to_parquet(os.path.join(out, 'data', 'chunk-000', 'episode_%06d.parquet' % ep), index=False)
        frames = sorted(glob.glob(os.path.join(rec, 'frames', '*.jpg')))
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', os.path.join(rec, 'frames', '%06d.jpg'),
                        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-g', '2', os.path.join(vdir, 'episode_%06d.mp4' % ep)], check=True)
        from PIL import Image
        w, h = Image.open(frames[0]).size
        hw = (h, w)
        es = {'timestamp': stats(ts), 'frame_index': stats(df['frame_index']), 'episode_index': stats(df['episode_index']),
              'index': stats(df['index']), 'task_index': stats(df['task_index']), 'observation.images.' + cam: image_stats(frames),
              'observation.state': stats(st), 'action': stats(ac)}
        with open(os.path.join(meta_dir, 'episodes.jsonl'), 'a') as f:
            f.write(json.dumps({'episode_index': ep, 'tasks': [task], 'length': n}) + '\n')
        with open(os.path.join(meta_dir, 'episodes_stats.jsonl'), 'a') as f:
            f.write(json.dumps({'episode_index': ep, 'stats': es}) + '\n')
        idx0 += n
        print('에피소드 %d: %s, %d 프레임' % (ep, rec, n))
    with open(os.path.join(meta_dir, 'tasks.jsonl'), 'w') as f:
        for i, t in enumerate(tasks):
            f.write(json.dumps({'task_index': i, 'task': t}) + '\n')
    n_ep = sum(1 for _ in open(os.path.join(meta_dir, 'episodes.jsonl')))
    h, w = hw or (old['features']['observation.images.' + cam]['shape'][:2])
    json.dump(info_json(fps, cam, h, w, n_ep, idx0, len(tasks)), open(info_p, 'w'), indent=4)
    print('끝: %s (에피소드 %d, 프레임 %d)' % (out, n_ep, idx0))


if __name__ == '__main__':
    main()
