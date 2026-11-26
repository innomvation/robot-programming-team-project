#!/usr/bin/env python3
"""LeRobot v2.1 시범을 '표준 접근 자세에 온 장면부터' 잘라 새 데이터셋으로 만든다 (11/21 팀장).

모방학습을 'IK 로 물체 가까이 → 마지막 집기만 정책' 으로 바꾸므로, 이미 녹화한 시범에서 먼 데서 다가오는 앞부분을 버린다.
표준 접근 자세 정의는 팔 쪽과 같은 파일을 쓴다: table_setting_ws/src/ts_webots_sim/scripts/approach_pose.py

에피소드마다
  1) 쥐는 프레임 kc: 그리퍼(gripper_joint_1, 열림 ≈ 0.55, 닫힘 ≈ -0.08)가 처음 값보다 0.08 넘게 내려가 10 프레임 이어지는 첫 프레임
  2) 쥘 자리 = kc 의 손끝 위치 (FK, omx_ik.fk)
  3) 0..kc 프레임마다 표준 접근 자세 비용 (approach_pose.cost: 높이·숙임·바로 위에서 벗어남) → 최소 비용 + 0.3 안에 드는 첫 프레임 = 시작
  4) 끝 (--end lift, 기본): 쥔 뒤 손끝이 다시 쥘 자리 + H0 위로 올라온 프레임 + 0.5 s. --end episode 면 에피소드 끝까지
  5) 빼는 것: 쥐기 없음 / 처음부터 닫힘 / 영상이 데이터보다 짧음 / 최소 비용 > --max-cost / 시작→쥐기 < --min-pre 프레임 / 잘린 길이 < --min-len
출력: 같은 형식의 새 데이터셋 (parquet + 잘라 다시 인코딩한 mp4, meta 의 episodes·episodes_stats·info 다시 계산)
      + trim_report.csv (에피소드마다 시작·끝·쥐기 프레임, 시작 높이·숙임·관절값, 뺀 이유) + 시작 장면 PNG (--png-dir)

usage:
  ~/lerobot-venv/bin/python -I tools/trim_lerobot_to_approach.py SRC_DATASET OUT_DATASET [--end lift|episode]
        [--max-cost 2.0] [--min-pre 15] [--min-len 45] [--png-dir DIR] [--dry]
받은 데이터 폴더 안에서 실행하지 않는다 (경로만 인자로 넘김).
"""
import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'table_setting_ws/src/ts_webots_sim/scripts'))
import approach_pose as AP  # noqa: E402
import omx_ik  # noqa: E402

VKEY_DEFAULT = 'observation.images.camera1'


def find_grasp(g, drop=0.08, hold=10, head=15):
    g0 = float(np.median(g[:head]))
    if g0 < 0.3:
        return None, g0, '처음부터 그리퍼가 닫혀 있음 (g0=%.2f)' % g0
    low = g < g0 - drop
    for k in range(len(g) - hold):
        if low[k:k + hold].all():
            return k, g0, None
    return None, g0, '쥐기(그리퍼 닫힘) 없음'


def plan_episode(s, fps, args):
    """s: (N, 6) observation.state. 반환 dict (keep, why, start, end, kc, ...)."""
    n = len(s)
    kc, g0, why = find_grasp(s[:, 5])
    out = {'length': n, 'g_open': round(g0, 3)}
    if kc is None:
        return dict(out, keep=False, why=why)
    gx = omx_ik.fk(list(s[kc, :5]))
    c = np.array([AP.cost(q, gx)[3] for q in s[:kc + 1]])
    cmin = float(c.min())
    if getattr(args, 'start_mode', 'cost') == 'over':
        # 11/26 컵: 접근 뒤 보정 (cup_refine) 이 손끝을 컵 바로 위, 시범 시작 구도로 맞춘다 (실물 보정 뒤 자세: 쥘 자리 위 6~8 cm, 숙임 1.11~1.18).
        # 그래서 시작 = 손끝이 쥘 자리 (kc 의 손끝) 바로 위 (수평 over_dxy 안), 높이 over_h 범위, 숙임 over_pitch ± tol 인 첫 프레임 = 거기서 내려오기 시작
        tips = np.array([omx_ik.fk(list(q[:5])) for q in s[:kc + 1]])
        dxy_t = np.hypot(tips[:, 0] - gx[0], tips[:, 1] - gx[1]); h_t = tips[:, 2] - gx[2]
        pt = np.array([AP.pitch_of(q) for q in s[:kc + 1]])
        ok = (dxy_t <= args.over_dxy) & (h_t >= args.over_h[0]) & (h_t <= args.over_h[1]) & (np.abs(pt - args.over_pitch) <= args.over_pitch_tol)
        idx = np.nonzero(ok)[0]
        if not len(idx):
            return dict(out, keep=False, kc=kc, cost_min=round(cmin, 3),
                        why='손끝이 쥘 자리 바로 위 (수평 %.1f cm 안, 높이 %.0f~%.0f cm, 숙임 %.2f±%.2f) 에서 내려오는 프레임이 없음 (쥐기 전 최소 수평 %.1f cm)'
                        % (args.over_dxy * 100, args.over_h[0] * 100, args.over_h[1] * 100, args.over_pitch, args.over_pitch_tol, dxy_t.min() * 100))
        start = int(idx[0])
        cmin = float(c[start])        # 이 방식에서는 시작 프레임의 표준 자세 비용을 기록만 한다 (거르는 데 안 씀)
    else:
        start = int(np.nonzero(c <= cmin + 0.3)[0][0])
    dz, dp, dxy, cs = AP.cost(s[start], gx)
    end = n
    if args.end == 'lift':
        for k in range(kc + 10, n):
            if omx_ik.fk(list(s[k, :5]))[2] >= gx[2] + AP.H0:
                end = min(n, k + int(0.5 * fps))
                break
    tip = omx_ik.fk(list(s[start, :5]))
    out.update(kc=kc, start=start, end=end, new_length=end - start, pre_frames=kc - start, cost_min=round(cmin, 3),
               cost_start=round(cs, 3), grasp_xyz=[round(v, 4) for v in gx], start_tip_xyz=[round(v, 4) for v in tip],
               start_h=round(tip[2] - gx[2], 4), start_pitch=round(AP.pitch_of(s[start]), 3), start_dxy=round(dxy, 4),
               start_q=[round(float(v), 4) for v in s[start]],
               grasp_r=round(math.hypot(gx[0] - omx_ik.J1[0], gx[1] - omx_ik.J1_Y), 4))
    if getattr(args, 'start_mode', 'cost') != 'over' and cmin > args.max_cost:
        return dict(out, keep=False, why='표준 자세와 너무 다름 (최소 비용 %.2f > %.2f: dz %+.3f m, 숙임 %+.2f rad, 옆 %.3f m)'
                    % (cmin, args.max_cost, dz, dp, dxy))
    if kc - start < args.min_pre:
        return dict(out, keep=False, why='시작→쥐기 %d 프레임 < %d' % (kc - start, args.min_pre))
    if end - start < args.min_len:
        return dict(out, keep=False, why='잘린 길이 %d 프레임 < %d' % (end - start, args.min_len))
    return dict(out, keep=True, why='')


def num_samples(n, lo=100, hi=10000, power=0.75):
    """lerobot compute_stats.estimate_num_samples 와 같은 규칙 (영상 통계 표본 수)."""
    if n < lo:
        return n
    return max(lo, min(int(n ** power), hi))


def vec_stats(a):
    a = np.asarray(a, dtype=np.float64)
    if a.ndim == 1:
        a = a[:, None]
    return {'min': a.min(0).tolist(), 'max': a.max(0).tolist(), 'mean': a.mean(0).tolist(), 'std': a.std(0).tolist(),
            'count': [len(a)]}


def cut_video(src, dst, start, end, fps):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    cmd = ['ffmpeg', '-v', 'error', '-y', '-i', src, '-vf',
           'select=between(n\\,%d\\,%d),setpts=N/(%d*TB)' % (start, end - 1, fps), '-r', str(fps), '-fps_mode', 'cfr',
           '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-g', '2', '-crf', '23', '-an', dst]
    subprocess.run(cmd, check=True)


def video_frames(path):
    out = subprocess.run(['ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0', '-show_entries',
                          'stream=nb_read_frames', '-of', 'csv=p=0', path], capture_output=True, text=True)
    try:
        return int(out.stdout.strip().split(',')[0])
    except ValueError:
        return 0


def read_frames(path, idx):
    import cv2
    cap = cv2.VideoCapture(path)
    want, out, k = set(int(i) for i in idx), {}, 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if k in want:
            out[k] = fr
        k += 1
    cap.release()
    return out, k


def image_stats(path, n):
    """lerobot v2.1 episodes_stats 의 영상 항목: 표본 프레임을 0..1 로, 채널별 (3,1,1)."""
    idx = np.round(np.linspace(0, n - 1, num_samples(n))).astype(int)
    fr, total = read_frames(path, idx)
    a = np.stack([fr[i][:, :, ::-1] for i in sorted(fr)]).astype(np.float64) / 255.0   # BGR → RGB
    st = {'min': a.min((0, 1, 2)), 'max': a.max((0, 1, 2)), 'mean': a.mean((0, 1, 2)), 'std': a.std((0, 1, 2))}
    d = {k: [[[float(v)]] for v in st[k]] for k in st}
    d['count'] = [len(fr)]
    return d, total


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('--end', choices=('lift', 'episode'), default='lift')
    ap.add_argument('--max-cost', type=float, default=2.0)
    ap.add_argument('--min-pre', type=int, default=15)
    ap.add_argument('--min-len', type=int, default=45)
    ap.add_argument('--start-mode', choices=('cost', 'over'), default='cost',
                    help='cost: 표준 접근 자세 비용이 가장 작은 프레임 (기본). over: 손끝이 쥘 자리 바로 위에서 내려오기 시작하는 첫 프레임 (보정 뒤 자세, 11/26 컵)')
    ap.add_argument('--over-dxy', type=float, default=0.015, help='over: 쥘 자리와의 수평 거리 상한 m')
    ap.add_argument('--over-h', type=float, nargs=2, default=(0.05, 0.095), metavar=('MIN', 'MAX'), help='over: 쥘 자리 위 손끝 높이 범위 m')
    ap.add_argument('--over-pitch', type=float, default=1.15, help='over: 숙임 (q2+q3+q4) 기준 rad (실물 보정 뒤 1.11~1.18)')
    ap.add_argument('--over-pitch-tol', type=float, default=0.15, help='over: 숙임 허용 폭 rad')
    ap.add_argument('--png-dir')
    ap.add_argument('--dry', action='store_true', help='보고서만 (데이터셋을 쓰지 않음)')
    args = ap.parse_args()

    info = json.load(open(os.path.join(args.src, 'meta/info.json')))
    assert info.get('codebase_version') == 'v2.1', 'v2.1 만 지원: %s' % info.get('codebase_version')
    fps, cs = int(info['fps']), int(info['chunks_size'])
    vkeys = [k for k, v in info['features'].items() if v.get('dtype') == 'video'] or [VKEY_DEFAULT]
    eps = [json.loads(l) for l in open(os.path.join(args.src, 'meta/episodes.jsonl')) if l.strip()]
    if os.path.exists(args.out) and not args.dry:
        sys.exit('출력 폴더가 이미 있음: %s' % args.out)

    rows, kept = [], []
    for ep in eps:
        e = ep['episode_index']
        p = os.path.join(args.src, info['data_path'].format(episode_chunk=e // cs, episode_index=e))
        t = pq.read_table(p)
        s = np.array(t.column('observation.state').to_pylist(), dtype=np.float64)
        r = plan_episode(s, fps, args)
        r['episode_index'] = e
        if r['keep']:
            for vk in vkeys:
                sv = os.path.join(args.src, info['video_path'].format(episode_chunk=e // cs, video_key=vk, episode_index=e))
                nv = video_frames(sv)
                if nv < r['end']:
                    r.update(keep=False, why='영상 프레임 %d 개 < 자를 끝 %d (데이터 %d, 영상이 잘려 있음)' % (nv, r['end'], len(s)))
        rows.append(r)
        if r['keep']:
            kept.append((ep, t, r))
    print('%s: 사용 %d / 전체 %d' % (os.path.basename(args.src.rstrip('/')), len(kept), len(eps)))

    report_dir = args.out if not args.dry else (args.png_dir or '.')
    os.makedirs(report_dir, exist_ok=True)
    cols = ['episode_index', 'keep', 'why', 'length', 'kc', 'start', 'end', 'new_length', 'pre_frames', 'cost_min',
            'cost_start', 'start_h', 'start_pitch', 'start_dxy', 'grasp_r', 'grasp_xyz', 'start_tip_xyz', 'start_q', 'g_open']
    with open(os.path.join(report_dir, 'trim_report.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, '') for k in cols})
    if args.dry:
        return

    os.makedirs(os.path.join(args.out, 'meta'))
    shutil.copy(os.path.join(args.src, 'meta/tasks.jsonl'), os.path.join(args.out, 'meta/tasks.jsonl'))
    index0, ep_lines, st_lines, starts = 0, [], [], []
    for ne, (ep, t, r) in enumerate(kept):
        a, b = r['start'], r['end']
        n = b - a
        sub = t.slice(a, n)
        fi = np.arange(n, dtype=np.int64)
        new = {
            'timestamp': pa.array((fi / fps).astype(np.float32), type=t.schema.field('timestamp').type),
            'frame_index': pa.array(fi), 'episode_index': pa.array(np.full(n, ne, dtype=np.int64)),
            'index': pa.array(index0 + fi),
        }
        arrays = [new.get(name, sub.column(name)) for name in t.schema.names]
        nt = pa.Table.from_arrays(arrays, schema=t.schema)
        dp = os.path.join(args.out, info['data_path'].format(episode_chunk=ne // cs, episode_index=ne))
        os.makedirs(os.path.dirname(dp), exist_ok=True)
        pq.write_table(nt, dp)
        stats = {}
        for name in t.schema.names:
            col = nt.column(name).to_pylist()
            stats[name] = vec_stats(np.array(col, dtype=np.float64))
        for vk in vkeys:
            e = ep['episode_index']
            sv = os.path.join(args.src, info['video_path'].format(episode_chunk=e // cs, video_key=vk, episode_index=e))
            dv = os.path.join(args.out, info['video_path'].format(episode_chunk=ne // cs, video_key=vk, episode_index=ne))
            cut_video(sv, dv, a, b, fps)
            stats[vk], total = image_stats(dv, n)
            if total != n:
                print('  경고: ep %d → %d 영상 프레임 %d != 데이터 %d' % (e, ne, total, n))
        ep_lines.append({'episode_index': ne, 'tasks': ep['tasks'], 'length': n})
        st_lines.append({'episode_index': ne, 'stats': stats})
        starts.append((ne, r))
        index0 += n
    with open(os.path.join(args.out, 'meta/episodes.jsonl'), 'w') as f:
        f.writelines(json.dumps(x, ensure_ascii=False) + '\n' for x in ep_lines)
    with open(os.path.join(args.out, 'meta/episodes_stats.jsonl'), 'w') as f:
        f.writelines(json.dumps(x) + '\n' for x in st_lines)
    ni = dict(info)
    ni.update(total_episodes=len(kept), total_frames=index0, total_videos=len(kept) * len(vkeys),
              total_chunks=max(1, math.ceil(len(kept) / cs)), splits={'train': '0:%d' % len(kept)})
    json.dump(ni, open(os.path.join(args.out, 'meta/info.json'), 'w'), indent=4, ensure_ascii=False)
    # 원래 에피소드 번호 ↔ 새 번호 (trim_report 와 같이 봄)
    json.dump({ne: r['episode_index'] for ne, r in starts}, open(os.path.join(args.out, 'trim_source_index.json'), 'w'))

    if args.png_dir and starts:
        save_pngs(args, info, vkeys[0], starts, cs)


def save_pngs(args, info, vk, starts, cs):
    import cv2
    os.makedirs(args.png_dir, exist_ok=True)
    name = os.path.basename(args.out.rstrip('/'))
    pick = [starts[int(round(i))] for i in np.linspace(0, len(starts) - 1, min(4, len(starts)))]
    tiles = []
    for ne, r in pick:
        dv = os.path.join(args.out, info['video_path'].format(episode_chunk=ne // cs, video_key=vk, episode_index=ne))
        fr, _ = read_frames(dv, [0])
        im = fr[0].copy()
        txt = ['%s ep%d (orig %d) start f%d' % (name, ne, r['episode_index'], r['start']),
               'h=%.3f m pitch=%.2f dxy=%.3f m' % (r['start_h'], r['start_pitch'], r['start_dxy'])]
        for i, tx in enumerate(txt):
            cv2.putText(im, tx, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(im, tx, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        p = os.path.join(args.png_dir, '%s_start_ep%03d.png' % (name, ne))
        cv2.imwrite(p, im)
        tiles.append(im)
    while len(tiles) < 4:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:4])])
    cv2.imwrite(os.path.join(args.png_dir, '%s_start_grid.png' % name), cv2.resize(grid, (960, 720)))


if __name__ == '__main__':
    main()
