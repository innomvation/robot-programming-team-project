#!/usr/bin/env python3
"""'실제로 집은 물체'를 목표로 정하고, 쥐는 순간부터 시간을 거꾸로 추적해 시작 프레임까지 잇는다.

wrist_detect_lerobot.py 의 검출(json)을 읽어 track/target_cls 를 이 방법으로 바꿔 쓴다(--suffix 로 새 파일).

1) 쥐는 프레임 g = 잘린 에피소드의 pre_frames (trim_lerobot_to_approach.py 의 kc - start).
   손목 카메라에는 손가락이 보이지 않는다(카메라가 그리퍼보다 약 49도 더 아래를 봄, docs/design/grasp-research-1118.md).
   그래서 '그리퍼 사이' 대신 이 성질을 쓴다: 쥔 뒤 들어 올리는 동안 쥔 물체는 카메라와 같이 움직여 화면에서 거의 멈춰 있고,
   나머지는 흘러간다. g(또는 g 근처에서 검출이 있는 첫 프레임)의 각 검출을 g 이후 45 프레임 동안 IoU 로 따라가며
   '평균 이동 px + 놓친 프레임 벌점'이 가장 작은 것을 목표로 고른다.
2) g 에서 0 까지 거꾸로: 이전 상자와 IoU>0.3 인 검출(종류 무관, 같은 종류 우선).
3) 끊기면 FK 예측: 쥘 자리(손끝, omx_ik.fk(q[g]))를 프레임마다 손목 카메라에 투영한 모델 위치의 '변화량'을
   마지막으로 본 상자 중심에 더한 곳 근처(대각선 20% 안) 검출을 고른다. 없으면 상자를 그 변화량만큼 옮겨 유지한다.
   카메라 모델: 손끝에 붙고, 광축은 그리퍼 축에서 49도 아래, 초점 거리 f(px). 화면 축 방향(8가지)·굴림 부호·f 는
   IoU 로 잘 이어진 구간의 실제 상자 이동과 가장 잘 맞는 것을 데이터셋마다 고른다(캘리브레이션 대신). 맞음이 '안 움직임'
   기준보다 나쁘면 FK 이동을 끄고 마지막 위치를 유지한다.

사용: python grasp_target_track.py --det detections/X.json --data <trimmed>/X --out detections_grasp/X.json
"""
import argparse, json, math, os, sys, glob
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "table_setting_ws/src/ts_webots_sim/scripts"))
import omx_ik  # noqa: E402

CAM_DOWN = math.radians(49.0)


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def ctr(b):
    return np.array([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2])


def follow(frames, start_box, cls, rng):
    """start_box 를 rng 순서 프레임에서 IoU 로 따라간다. 반환 [(i, box or None)]."""
    cur, out = start_box, []
    for i in rng:
        c = [d for d in frames[i] if iou(d, cur) > 0.3]
        if c:
            cur = max(c, key=lambda d: (d[5] == cls, iou(d, cur)))[:4] + [0, cls]
            out.append((i, cur[:4]))
        else:
            out.append((i, None))
    return out


def cam_axes(q, sgn_roll, conf):
    q1, q2, q3, q4, q5 = q
    p = q2 + q3 + q4
    x = np.array([math.cos(p) * math.cos(q1), math.cos(p) * math.sin(q1), -math.sin(p)])  # 그리퍼 축(손끝 방향)
    y0 = np.array([-math.sin(q1), math.cos(q1), 0.0])
    z0 = np.cross(x, y0)
    r = sgn_roll * q5
    y = math.cos(r) * y0 + math.sin(r) * z0
    z = np.cross(x, y)
    if conf < 0:
        return x, z
    o = math.cos(CAM_DOWN) * x - math.sin(CAM_DOWN) * z  # 광축
    right, down = y, np.cross(o, y)
    rot, flip = conf % 4, conf // 4
    for _ in range(rot):
        right, down = down, -right
    if flip:
        right = -right
    return o, right, down


def project(q, W, f, sgn_roll, conf, back=0.0, up=0.0, w=640, h=480):
    o, r, d = cam_axes(q, sgn_roll, conf)
    x, z = cam_axes(q, sgn_roll, -1)
    C = np.array(omx_ik.fk(list(q))) - back * x + up * z  # 카메라는 손끝에서 그리퍼 축 뒤로 back, 위로 up
    v = np.asarray(W) - C
    zc = max(v @ o, 0.02)
    return np.array([w / 2 + f * (v @ r) / zc, h / 2 + f * (v @ d) / zc])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--det", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--post", type=int, default=45)
    a = ap.parse_args()
    R = json.load(open(a.det))
    states = {}
    for pq in sorted(glob.glob(os.path.join(a.data, "data/chunk-*/episode_*.parquet"))):
        ep = int(os.path.basename(pq).split("_")[1].split(".")[0])
        states[ep] = np.stack(pd.read_parquet(pq)["observation.state"].values)
    # 1) 쥔 물체 고르기 + 2) 거꾸로 IoU 추적
    segs, info = {}, {}
    for ep_s, E in R["episodes"].items():
        ep = int(ep_s); fr = E["frames"]; n = len(fr)
        g = min(E["pre_frames"], n - 1)
        g0 = next((k for k in sorted(range(max(0, g - 15), min(n, g + 16)), key=lambda k: abs(k - g)) if fr[k]), None)
        best, why = None, ""
        if g0 is not None:
            scores = []
            for d in fr[g0]:
                tr = follow(fr, d[:4], d[5], range(g0 + 1, min(n, g0 + 1 + a.post)))
                c0 = ctr(d)
                mv = [np.linalg.norm(ctr(b) - c0) for _, b in tr if b is not None]
                miss = sum(b is None for _, b in tr)
                s = (np.mean(mv) if mv else 0.0) + 150.0 * miss / max(len(tr), 1) if tr else 0.0
                scores.append((s, d))
            s, best = min(scores, key=lambda t: t[0])
            why = "post_score=%.0f" % s
        info[ep] = dict(g=g, g0=g0, why=why, cls=None if best is None else best[5])
        if best is None:
            segs[ep] = None; continue
        cls = best[5]
        back = follow(fr, best[:4], cls, range(g0 - 1, -1, -1))
        fwd = follow(fr, best[:4], cls, range(g0 + 1, n))
        tb = [None] * n
        tb[g0] = best[:4]
        for i, b in back + fwd:
            tb[i] = b
        # 끊긴 뒤 이어진 것은 믿지 않도록 연속 구간만 남긴다
        for seq in (range(g0 - 1, -1, -1), range(g0 + 1, n)):
            broken = False
            for i in seq:
                if tb[i] is None:
                    broken = True
                elif broken:
                    tb[i] = None
        segs[ep] = (cls, tb, list(omx_ik.fk(list(states[ep][min(g, len(states[ep]) - 1), :5]))))
    # 3) 카메라 모델 고르기: 이어진 구간의 프레임 간 상자 이동과 모델 이동 비교
    pairs = []
    for ep, sg in segs.items():
        if sg is None: continue
        cls, tb, W = sg
        q = states[ep]
        for i in range(0, len(tb) - 15, 5):  # 15 프레임(0.5 s) 떨어진 두 프레임의 이동을 비교
            j = i + 15
            if tb[i] is not None and tb[j] is not None and j < len(q):
                pairs.append((q[i, :5], q[j, :5], W, ctr(tb[j]) - ctr(tb[i])))
    base_err = np.median([np.linalg.norm(p[3]) for p in pairs]) if pairs else 1e9
    best_m, best_err = None, base_err
    ranked = []
    for f in (600.0, 880.0, 1200.0):
        for sr in (1, -1):
            for conf in range(8):
                for back in (0.0, 0.05, 0.10):
                    for up in (-0.04, 0.0, 0.04, 0.08):
                        m = (f, sr, conf, back, up)
                        e = np.median([np.linalg.norm((project(qj, W, *m) - project(qi, W, *m)) - dd)
                                       for qi, qj, W, dd in pairs[::3]])
                        ranked.append((e, m))
                        if e < best_err:
                            best_m, best_err = m, e
    print("top models", sorted(ranked)[:3])
    use_fk = best_m is not None and best_err < 0.8 * base_err
    print("camera model", best_m, "err %.2f px vs no-motion %.2f px, use_fk=%s, pairs=%d" % (best_err, base_err, use_fk, len(pairs)))
    # 4) 빈 곳 채우기 (FK 예측 근처 검출 or 이동)
    stats = dict(n=0, iou=0, fk_det=0, fk_shift=0, hold=0)
    for ep_s, E in R["episodes"].items():
        ep = int(ep_s); fr = E["frames"]; n = len(fr); w, h = E["w"], E["h"]
        diag = math.hypot(w, h)
        sg = segs[ep]
        if sg is None:
            E["track"] = [[0, 0, 0, 0, 1]] * n; E["target_cls"] = None; E["grasp_info"] = info[ep]; continue
        cls, tb, W = sg
        q = states[ep]
        P = (lambda i: project(q[min(i, len(q) - 1), :5], W, *best_m)) if use_fk else None
        out = [None] * n
        g0 = info[ep]["g0"]
        out[g0] = list(tb[g0]) + [0]
        for seq in (range(g0 - 1, -1, -1), range(g0 + 1, n)):
            last_i = g0; last = list(tb[g0])
            for i in seq:
                stats["n"] += 1
                if tb[i] is not None:
                    out[i] = list(tb[i]) + [0]; last_i, last = i, list(tb[i]); stats["iou"] += 1; continue
                c = [d for d in fr[i] if iou(d, last) > 0.3]
                if c:
                    b = max(c, key=lambda d: (d[5] == cls, iou(d, last)))[:4]
                    out[i] = list(b) + [0]; last_i, last = i, list(b); stats["iou"] += 1; continue
                if use_fk:
                    dlt = P(i) - P(last_i)
                    dlt = np.clip(dlt, -0.5 * w, 0.5 * w)
                    pc = ctr(last) + dlt
                    near = [d for d in fr[i] if np.linalg.norm(ctr(d) - pc) < 0.2 * diag]
                    if near:
                        b = min(near, key=lambda d: (d[5] != cls, np.linalg.norm(ctr(d) - pc)))[:4]
                        out[i] = list(b) + [0]; last_i, last = i, list(b); stats["fk_det"] += 1; continue
                    sb = [last[0] + dlt[0], last[1] + dlt[1], last[2] + dlt[0], last[3] + dlt[1]]
                    out[i] = sb + [1]; stats["fk_shift"] += 1
                else:
                    out[i] = list(last) + [1]; stats["hold"] += 1
        E["track"] = [[round(float(v), 1) for v in t[:4]] + [int(t[4])] for t in out]
        E["target_cls"] = cls
        E["grasp_info"] = info[ep]
    R["grasp_track"] = dict(camera_model=best_m, model_err_px=float(best_err), nomotion_err_px=float(base_err),
                            use_fk=bool(use_fk), fill=stats)
    print(stats)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(R, open(a.out, "w"))


if __name__ == "__main__":
    main()
