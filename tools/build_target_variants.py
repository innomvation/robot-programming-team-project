#!/usr/bin/env python3
"""잘린 시범(LeRobot v2.1) 여러 개를 하나로 합치며 목표 물체 기반 변형 데이터셋을 만든다 (v2.1 로 쓴 뒤 공식 도구로 v3.0 변환).

mode
  base : 영상 그대로 (비교 기준)
  crop : 방법 1. 목표 상자 중심을 가운데로 둔 정사각형(한 변 --crop px, 밖은 검정)을 잘라 원래 크기(640x480)로 늘린다.
         중심은 지수 평활(alpha 0.3)로 떨림을 줄인다. 추적 상자는 wrist_detect_lerobot.py 결과를 쓴다.
  mask : 방법 3. camera1 그대로 + observation.images.target_mask (목표 상자 흰색, 나머지 검정, 3채널)

모든 영상은 같은 설정(libx264, yuv420p, g=2, crf 23)으로 다시 인코딩한다(기준과 같은 조건).
사용: python build_target_variants.py --mode crop --out DIR --src A_dir:A_det.json --src B_dir:B_det.json --task "pick plate"
"""
import argparse, json, os, glob
import numpy as np
import pandas as pd
import av, cv2

CAM = "observation.images.camera1"
MASK = "observation.images.target_mask"


def encode(frames, path, fps):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    c = av.open(path, "w")
    s = c.add_stream("libx264", rate=fps)
    s.width, s.height, s.pix_fmt = frames[0].shape[1], frames[0].shape[0], "yuv420p"
    s.options = {"g": "2", "crf": "23"}
    for f in frames:
        for p in s.encode(av.VideoFrame.from_ndarray(f, format="rgb24")):
            c.mux(p)
    for p in s.encode():
        c.mux(p)
    c.close()


def crop_frames(frames, track, side):
    h, w = frames[0].shape[:2]
    out, c = [], None
    pad = side
    for f, t in zip(frames, track):
        cc = np.array([(t[0] + t[2]) / 2, (t[1] + t[3]) / 2]) if t[2] > t[0] else np.array([w / 2, h / 2])
        c = cc if c is None else 0.7 * c + 0.3 * cc
        big = cv2.copyMakeBorder(f, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=0)
        x0, y0 = int(round(c[0] - side / 2)) + pad, int(round(c[1] - side / 2)) + pad
        out.append(cv2.resize(big[y0:y0 + side, x0:x0 + side], (w, h), interpolation=cv2.INTER_AREA))
    return out


def mask_frames(frames, track):
    h, w = frames[0].shape[:2]
    out = []
    for t in track:
        m = np.zeros((h, w, 3), np.uint8)
        if t[2] > t[0]:
            m[int(max(0, t[1])):int(min(h, t[3])), int(max(0, t[0])):int(min(w, t[2]))] = 255
        out.append(m)
    return out


def num_stats(x):
    x = np.asarray(x, dtype=np.float64)
    if x.ndim == 1:
        x = x[:, None]
    return {"min": x.min(0).tolist(), "max": x.max(0).tolist(), "mean": x.mean(0).tolist(),
            "std": x.std(0).tolist(), "count": [len(x)]}


def img_stats(frames):
    x = np.stack(frames[::5]).astype(np.float64) / 255.0  # (N,H,W,3)
    r = lambda v: [[[float(a)]] for a in v]
    return {"min": r(x.min((0, 1, 2))), "max": r(x.max((0, 1, 2))), "mean": r(x.mean((0, 1, 2))),
            "std": r(x.std((0, 1, 2))), "count": [len(frames)]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["base", "crop", "mask"], required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--src", action="append", required=True, help="dataset_dir:detections.json")
    ap.add_argument("--task", default="pick plate")
    ap.add_argument("--crop", type=int, default=400)
    a = ap.parse_args()
    out = a.out
    os.makedirs(os.path.join(out, "meta"), exist_ok=True)
    info = None
    ep_new, gidx, eps_meta, eps_stats, index_map = 0, 0, [], [], []
    for spec in a.src:
        d, detp = spec.split(":")
        R = json.load(open(detp))
        sinfo = json.load(open(os.path.join(d, "meta/info.json")))
        if info is None:
            info = json.loads(json.dumps(sinfo))
        fps = sinfo["fps"]
        for pq in sorted(glob.glob(os.path.join(d, "data/chunk-*/episode_*.parquet"))):
            ep = int(os.path.basename(pq).split("_")[1].split(".")[0])
            df = pd.read_parquet(pq)
            v = glob.glob(os.path.join(d, "videos/chunk-*", CAM, "episode_%06d.mp4" % ep))[0]
            frames = [f.to_ndarray(format="rgb24") for f in av.open(v).decode(video=0)]
            n = min(len(frames), len(df))
            frames, df = frames[:n], df.iloc[:n].copy()
            tr = R["episodes"][str(ep)]["track"][:n]
            cam = crop_frames(frames, tr, a.crop) if a.mode == "crop" else frames
            encode(cam, os.path.join(out, "videos/chunk-000", CAM, "episode_%06d.mp4" % ep_new), fps)
            st = {}
            if a.mode == "mask":
                mk = mask_frames(frames, tr)
                encode(mk, os.path.join(out, "videos/chunk-000", MASK, "episode_%06d.mp4" % ep_new), fps)
                st[MASK] = img_stats(mk)
            df["episode_index"] = ep_new
            df["frame_index"] = np.arange(n)
            df["timestamp"] = (np.arange(n) / fps).astype(np.float32)
            df["index"] = np.arange(gidx, gidx + n)
            df["task_index"] = 0
            os.makedirs(os.path.join(out, "data/chunk-000"), exist_ok=True)
            df.to_parquet(os.path.join(out, "data/chunk-000/episode_%06d.parquet" % ep_new))
            for k in ["timestamp", "frame_index", "episode_index", "index", "task_index"]:
                st[k] = num_stats(df[k].values)
            for k in ["observation.state", "action"]:
                st[k] = num_stats(np.stack(df[k].values))
            st[CAM] = img_stats(cam)
            eps_meta.append({"episode_index": ep_new, "tasks": [a.task], "length": n})
            eps_stats.append({"episode_index": ep_new, "stats": st})
            index_map.append({"new": ep_new, "src": os.path.basename(d.rstrip("/")), "src_ep": ep})
            print(a.mode, ep_new, os.path.basename(d.rstrip("/")), ep, n, flush=True)
            ep_new += 1; gidx += n
    info["total_episodes"] = ep_new
    info["total_frames"] = gidx
    info["total_videos"] = ep_new * (2 if a.mode == "mask" else 1)
    info["total_tasks"] = 1
    info["splits"] = {"train": "0:%d" % ep_new}
    info["features"][CAM]["info"]["video.codec"] = "h264"
    if a.mode == "mask":
        info["features"][MASK] = json.loads(json.dumps(info["features"][CAM]))
    json.dump(info, open(os.path.join(out, "meta/info.json"), "w"), indent=4)
    with open(os.path.join(out, "meta/episodes.jsonl"), "w") as f:
        for e in eps_meta:
            f.write(json.dumps(e) + "\n")
    with open(os.path.join(out, "meta/episodes_stats.jsonl"), "w") as f:
        for e in eps_stats:
            f.write(json.dumps(e) + "\n")
    with open(os.path.join(out, "meta/tasks.jsonl"), "w") as f:
        f.write(json.dumps({"task_index": 0, "task": a.task}) + "\n")
    json.dump(index_map, open(os.path.join(out, "source_index.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
