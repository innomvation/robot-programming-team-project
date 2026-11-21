#!/usr/bin/env python3
"""LeRobot v2.1 데이터셋의 손목 카메라 영상 모든 프레임에 손목 YOLO 4종을 돌려 검출을 저장한다.

목표 물체 추적(target_track)도 같이 저장한다:
  - 첫 프레임에서 화면 가운데에 가장 가까운 검출(conf>=0.25)을 목표로 정한다.
  - 이후 프레임은 이전 상자와 IoU>0.3 인 검출(종류 무관, 같은 종류 우선), 없으면 같은 종류 검출 중 이전 상자와 IoU 가 가장 큰 것(없으면 중심이 가장 가까운 것,
    단 화면 대각선의 25% 안)을 고른다. 못 찾으면 마지막 위치를 유지한다(lost=1).

출력: <out>/<dataset_name>.json  {"names":..., "episodes":{ep: {"pre_frames":N, "frames":[[x1,y1,x2,y2,conf,cls],...]...,
      "track":[[x1,y1,x2,y2,lost],...]}}}

사용: python wrist_detect_lerobot.py --root <dataset> --models <dir> --out <dir>
"""
import argparse, csv, json, glob, os
import numpy as np
import av

MODELS = {  # 클래스 번호: (이름, 파일)
    0: ("plate", "plate_detector_wrist_1121.pt"),
    1: ("paper_cup", "paper_cup_detector_wrist_1119.pt"),
    2: ("spoon", "spoon_detector_wrist_1119.pt"),
    3: ("chopsticks", "chopsticks_detector_wrist_1119.pt"),
}
CONF = 0.25


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def center(b):
    return ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)


def track(frames, w, h):
    """frames: 프레임별 검출 리스트 -> 프레임별 [x1,y1,x2,y2,lost], 목표 클래스."""
    diag = (w * w + h * h) ** 0.5
    cx0, cy0 = w / 2, h / 2
    first = frames[0]
    cur, cls, out = None, None, []
    for i, dets in enumerate(frames):
        if cur is None:  # 아직 목표 없음: 가운데에 가장 가까운 검출
            if dets:
                d = min(dets, key=lambda d: np.hypot(center(d)[0] - cx0, center(d)[1] - cy0))
                cur, cls = d[:4], d[5]
                out.append(list(cur) + [0]); continue
            out.append([0, 0, 0, 0, 1]); continue
        cand = [d for d in dets if d[5] == cls]
        best = None
        # 접시를 컵 검출기가 잡는 등 종류가 바뀌어도 같은 물체면 따라간다 (IoU>0.3, 종류 무관)
        anyc = [d for d in dets if iou(d, cur) > 0.3]
        if anyc:
            best = max(anyc, key=lambda d: (d[5] == cls, iou(d, cur)))
        elif cand:
            bi = max(cand, key=lambda d: iou(d, cur))
            if iou(bi, cur) > 0.05:
                best = bi
            else:
                c = center(cur)
                bn = min(cand, key=lambda d: np.hypot(center(d)[0] - c[0], center(d)[1] - c[1]))
                if np.hypot(center(bn)[0] - c[0], center(bn)[1] - c[1]) < 0.25 * diag:
                    best = bn
        if best is not None:
            cur = best[:4]; out.append(list(cur) + [0])
        else:
            out.append(list(cur) + [1])
    # 첫 프레임에 목표가 없었으면 처음 찾은 상자로 앞을 채운다
    k = next((i for i, t in enumerate(out) if t[4] == 0), None)
    if k:
        for i in range(k):
            out[i] = out[k][:4] + [1]
    return out, cls


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--models", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--video-key", default="observation.images.camera1")
    ap.add_argument("--retrack", action="store_true", help="저장된 검출로 추적만 다시 한다")
    a = ap.parse_args()
    if a.retrack:
        p = os.path.join(a.out, os.path.basename(a.root.rstrip('/')) + ".json")
        R = json.load(open(p))
        for E in R["episodes"].values():
            E["track"], E["target_cls"] = track(E["frames"], E["w"], E["h"])
        json.dump(R, open(p, "w")); return
    from ultralytics import YOLO
    models = {c: YOLO(os.path.join(a.models, f)) for c, (_, f) in MODELS.items()}
    pre = {}
    rep = os.path.join(a.root, "trim_report.csv")
    if os.path.exists(rep):
        for r in csv.DictReader(open(rep)):
            pre[int(r["episode_index"])] = int(r["pre_frames"]) if r["keep"] == "True" else None
    # trim_report 의 episode_index 는 원본 번호. keep 된 것만 차례로 새 번호가 된다.
    kept = [k for k in sorted(pre) if pre[k] is not None]
    vids = sorted(glob.glob(os.path.join(a.root, "videos/chunk-*", a.video_key, "*.mp4")))
    res = {"names": {c: n for c, (n, _) in MODELS.items()}, "episodes": {}}
    for vi, v in enumerate(vids):
        ep = int(os.path.basename(v).split("_")[1].split(".")[0])
        imgs = [f.to_ndarray(format="bgr24") for f in av.open(v).decode(video=0)]
        h, w = imgs[0].shape[:2]
        frames = [[] for _ in imgs]
        for c, m in models.items():
            for s in range(0, len(imgs), 32):
                rs = m.predict(imgs[s:s + 32], conf=CONF, verbose=False, half=True)
                for j, r in enumerate(rs):
                    for b, cf in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy()):
                        frames[s + j].append([round(float(x), 1) for x in b] + [round(float(cf), 3), c])
        tr, cls = track(frames, w, h)
        res["episodes"][ep] = {"pre_frames": pre[kept[ep]] if ep < len(kept) else None,
                               "src_episode": kept[ep] if ep < len(kept) else None,
                               "w": w, "h": h, "target_cls": cls, "frames": frames, "track": tr}
        print(f"{os.path.basename(a.root)} ep{ep} n={len(imgs)} cls={cls}", flush=True)
    os.makedirs(a.out, exist_ok=True)
    json.dump(res, open(os.path.join(a.out, os.path.basename(a.root.rstrip('/')) + ".json"), "w"))


if __name__ == "__main__":
    main()
