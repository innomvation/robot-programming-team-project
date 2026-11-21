#!/usr/bin/env python3
"""학습된 ACT 체크포인트를 검증 에피소드에서 오프라인으로 잰다 (실물 없이).

- 각 프레임에서 정책이 낸 동작 묶음(chunk_size 스텝)과 실제 시범 동작의 L1 (원래 단위 rad, 패딩 제외).
  first = 첫 스텝만, chunk = 묶음 전체 평균.
- --flags 를 주면 옆 물체가 검출된 프레임만 따로 잰다 (side_object_stats.py 의 side_flags.json + 데이터셋 source_index.json).
- --speed 를 주면 배치 1 추론 시간(ms/forward, 전처리 포함)을 잰다.

사용: python eval_act_offline.py --ckpt runs/act_base/checkpoints/030000/pretrained_model \
        --repo local/plate_base --root datasets/v30_plate_base --episodes "[3,10,17]" [--flags ...] [--speed]
"""
import argparse, json, os, time
import numpy as np
import torch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True, nargs="+")
    ap.add_argument("--repo", required=True)
    ap.add_argument("--root", required=True)
    ap.add_argument("--episodes", required=True)
    ap.add_argument("--flags", default=None)
    ap.add_argument("--source-index", default=None)
    ap.add_argument("--speed", action="store_true")
    ap.add_argument("--groups", default=None, help='json {"새 에피소드 번호": "물체"} — 물체별 오차')
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    eps = json.loads(a.episodes)
    results = []
    for ck in a.ckpt:
        policy = ACTPolicy.from_pretrained(ck).to("cuda").eval()
        pre, post = make_pre_post_processors(policy.config, pretrained_path=ck)
        K = policy.config.chunk_size
        ds = LeRobotDataset(a.repo, root=a.root, episodes=eps,
                            delta_timestamps={"action": [i / 30 for i in range(K)]})
        side = None
        if a.flags:
            F = json.load(open(a.flags))
            S = {m["new"]: (m["src"], m["src_ep"]) for m in json.load(open(a.source_index))}
        dl = torch.utils.data.DataLoader(ds, batch_size=16, shuffle=False, num_workers=4)
        l1f, l1c, sflag, epi = [], [], [], []
        with torch.no_grad():
            for b in dl:
                gt = b["action"].clone().float()  # (B,K,6) 원래 단위
                pad = b["action_is_pad"].clone()
                epi += b["episode_index"].tolist()
                if a.flags:
                    for e, fi in zip(b["episode_index"].tolist(), b["frame_index"].tolist()):
                        src, sep = S[e]
                        sflag.append(F[src][str(sep)][fi])
                bb = pre(b)
                pred = policy.predict_action_chunk(bb)  # 정규화된 값
                B = pred.shape[0]
                pr = post(pred.reshape(B * K, -1)).reshape(B, K, -1).float().cpu()
                err = (pr - gt).abs().mean(-1)  # (B,K)
                m = (~pad).float()
                l1f += err[:, 0].tolist()
                l1c += ((err * m).sum(1) / m.sum(1).clamp(min=1)).tolist()
        l1f, l1c = np.array(l1f), np.array(l1c)
        r = {"ckpt": ck, "n": len(l1f), "l1_first": float(l1f.mean()), "l1_chunk": float(l1c.mean())}
        if a.flags:
            s = np.array(sflag, bool)
            r.update(n_side=int(s.sum()), l1_chunk_side=float(l1c[s].mean()) if s.any() else None,
                     l1_chunk_noside=float(l1c[~s].mean()))
        if a.groups:
            G = json.load(open(a.groups)) if os.path.exists(a.groups) else json.loads(a.groups)
            lab = np.array([G.get(str(e), "?") for e in epi])
            s = np.array(sflag, bool) if a.flags else None
            r["by_group"] = {}
            for g in sorted(set(lab)):
                k = lab == g
                d = {"n": int(k.sum()), "l1_chunk": float(l1c[k].mean())}
                if s is not None and (k & s).any():
                    d.update(n_side=int((k & s).sum()), l1_chunk_side=float(l1c[k & s].mean()))
                r["by_group"][g] = d
        if a.speed:
            b1 = {k: (v[:1] if torch.is_tensor(v) else v[:1]) for k, v in next(iter(
                torch.utils.data.DataLoader(ds, batch_size=1))).items()}
            ts = []
            for i in range(60):
                torch.cuda.synchronize(); t0 = time.perf_counter()
                with torch.no_grad():
                    p = policy.predict_action_chunk(pre(dict(b1)))
                    post(p[0])
                torch.cuda.synchronize(); ts.append(time.perf_counter() - t0)
            r["ms_per_forward"] = float(np.median(ts[10:]) * 1000)
            r["params_M"] = sum(p.numel() for p in policy.parameters()) / 1e6
        print(json.dumps(r), flush=True)
        results.append(r)
    if a.out:
        json.dump(results, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
