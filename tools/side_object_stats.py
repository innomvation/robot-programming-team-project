#!/usr/bin/env python3
"""wrist_detect_lerobot.py 결과로 '목표 옆 물체' 비율을 센다.

- 표본 프레임: 잘린 에피소드의 시작 프레임 + 쥐기 전까지 0.5 s 간격 (fps 30 -> 15 프레임마다)
- 목표: 추적 상자(첫 프레임에서 가운데에 가장 가까운 검출)
- 옆 물체: 목표가 아닌 검출. 같은 물체를 다른 검출기가 잡은 것(IoU>0.3 이거나 작은 상자의 80% 이상이 겹침)은 뺀다.
- 거리: 두 상자 가장자리 사이 간격(px, 겹치면 0), 중심 거리(px)

출력: 표(stdout, csv), 프레임별 표시(json: 옆 물체 프레임 목록), 예시 PNG
사용: python side_object_stats.py --det <detections dir> --data <trimmed dir> --out <dir>
"""
import argparse, json, os, glob, csv
import numpy as np


def inter(a, b):
    return max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))


def area(a):
    return max(0, a[2] - a[0]) * max(0, a[3] - a[1])


def same_obj(a, b):
    i = inter(a, b)
    u = area(a) + area(b) - i
    return (u > 0 and i / u > 0.3) or (min(area(a), area(b)) > 0 and i / min(area(a), area(b)) > 0.8)


def gap(a, b):
    dx = max(0, max(a[0], b[0]) - min(a[2], b[2]))
    dy = max(0, max(a[1], b[1]) - min(a[3], b[3]))
    return float(np.hypot(dx, dy))


def cdist(a, b):
    return float(np.hypot((a[0] + a[2] - b[0] - b[2]) / 2, (a[1] + a[3] - b[1] - b[3]) / 2))


def side_objects(frame_dets, tbox):
    return [d for d in frame_dets if not same_obj(d[:4], tbox)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--det", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--step", type=int, default=15)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows, examples, flags = [], [], {}
    for f in sorted(glob.glob(os.path.join(a.det, "*.json"))):
        name = os.path.basename(f)[:-5]
        R = json.load(open(f))
        names = R["names"]
        nF = nFs = nE = nEs = 0
        gaps, cds, cls_cnt, tcls = [], [], {}, {}
        flags[name] = {}
        for ep, E in R["episodes"].items():
            pre = E["pre_frames"] or len(E["frames"]) - 1
            idx = list(range(0, min(pre, len(E["frames"]) - 1) + 1, a.step))
            tcls[names[str(E["target_cls"])] if E["target_cls"] is not None else "none"] = \
                tcls.get(names[str(E["target_cls"])] if E["target_cls"] is not None else "none", 0) + 1
            hit = False
            # 모든 프레임의 옆 물체 여부(3단계 평가용)
            flags[name][ep] = [int(len(side_objects(d, t[:4])) > 0) for d, t in zip(E["frames"], E["track"])]
            for i in idx:
                t = E["track"][i][:4]
                so = side_objects(E["frames"][i], t)
                nF += 1
                if so:
                    nFs += 1; hit = True
                    g = min(gap(d[:4], t) for d in so); gaps.append(g)
                    cds.append(min(cdist(d[:4], t) for d in so))
                    for d in so:
                        cls_cnt[names[str(d[5])]] = cls_cnt.get(names[str(d[5])], 0) + 1
                    examples.append((g, name, int(ep), i, t, so))
            nE += 1; nEs += hit
        rows.append(dict(dataset=name, episodes=nE, side_ep=nEs, side_ep_pct=round(100 * nEs / nE, 1),
                         frames=nF, side_fr=nFs, side_fr_pct=round(100 * nFs / max(nF, 1), 1),
                         gap_med=round(float(np.median(gaps)), 0) if gaps else "",
                         gap_lt50_pct=round(100 * np.mean(np.array(gaps) < 50), 0) if gaps else "",
                         cdist_med=round(float(np.median(cds)), 0) if cds else "",
                         side_classes=json.dumps(cls_cnt), target_classes=json.dumps(tcls)))
    with open(os.path.join(a.out, "side_object_stats.csv"), "w") as fo:
        w = csv.DictWriter(fo, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    json.dump(flags, open(os.path.join(a.out, "side_flags.json"), "w"))
    for r in rows:
        print(r)
    # 예시: 데이터셋을 섞어 간격이 가까운 것 위주로 4장
    import av, cv2
    picked, seen = [], set()
    for ex in sorted(examples, key=lambda e: e[0]):
        if ex[1] not in seen:
            picked.append(ex); seen.add(ex[1])
    for ex in sorted(examples, key=lambda e: e[0]):
        if len(picked) >= 4:
            break
        if ex not in picked and all((ex[1], ex[2]) != (p[1], p[2]) for p in picked):
            picked.append(ex)
    for k, (g, name, ep, i, t, so) in enumerate(picked[:4]):
        v = glob.glob(os.path.join(a.data, name, "videos/chunk-*/observation.images.camera1/episode_%06d.mp4" % ep))[0]
        for j, fr in enumerate(av.open(v).decode(video=0)):
            if j == i:
                im = fr.to_ndarray(format="bgr24"); break
        cv2.rectangle(im, (int(t[0]), int(t[1])), (int(t[2]), int(t[3])), (0, 255, 0), 3)
        for d in so:
            cv2.rectangle(im, (int(d[0]), int(d[1])), (int(d[2]), int(d[3])), (0, 0, 255), 2)
            cv2.putText(im, "%s %.2f" % (R_names(d[5]), d[4]), (int(d[0]), max(15, int(d[1]) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(im, "%s ep%d f%d gap%.0fpx" % (name.replace("omx_f_", ""), ep, i, g), (5, 470),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        cv2.imwrite(os.path.join(a.out, "side_example_%d.png" % (k + 1)), im)


def R_names(c):
    return {0: "plate", 1: "cup", 2: "spoon", 3: "chopsticks"}[int(c)]


if __name__ == "__main__":
    main()
