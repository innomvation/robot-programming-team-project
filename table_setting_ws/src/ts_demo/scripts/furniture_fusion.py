#!/usr/bin/env python3
"""몸통 센서 셋(컬러 YOLO · 깊이 · 라이다)을 합쳐 '이 물체가 정말 식기함/식탁인가' 를 정하는 규칙. ROS 없음 (numpy 만).

왜: Webots 사진만으로 배운 YOLO 는 크기를 모른다. 90x45 검은 판을 31 장 중 19 장 holder 라고 했다 (11/22 시뮬 시험).
그래서 YOLO 가 holder/table 이라고 해도 **크기 증거(깊이 또는 라이다)가 그 클래스와 맞을 때만** 인정한다 (근본 수정).

센서마다 맡는 것 (서로의 약점을 메움):
  - YOLO (몸통 컬러): '무엇처럼 보이나' 와 사진 속 위치. 3 m 밖·가까이·깊이가 빈 검은 판에도 나옴. 약점: 크기를 모름.
  - 깊이 (몸통 깊이, 컬러에 맞춤): 보인 옆면 길이(양 끝이 진짜 끝일 때만 '잰 길이')와 윗면 높이(0.162~0.167 m).
    약점: 검은 판 양 끝을 잃음, 0.3 m 안은 없음, 깊이 방향 변은 못 잼.
  - 라이다 (/scan, 바닥 위 0.12 m = 판 옆면 높이): 종이컵 다리 직사각형 간격(식기함 49.7x31.2 / 식탁 약 54.7x52.2)과 곧은 옆면 길이.
    짧은 변(40 vs 61)을 가르는 가장 확실한 단서. 0.3 m 안·옆·뒤도 봄. 약점: 한 장에 다리가 다 안 보이면 '애매', 겉모습 모름.
판정:
  - 어느 센서든 그 클래스와 **어긋나면** (잰 변이 그 클래스 어느 변과도 3.5 cm 넘게 다름, 보인 길이만으로 이미 너무 김,
    윗면 높이가 판 높이 밖, 밑이 바닥까지 막힘(다리 없는 상자), 라이다가 다른 클래스라고 확정) -> class 'unknown', reason 에 이유.
    (11/23 15:07 실물: 라이다 크기만으로 65x61 근처 상자를 식탁으로 등록함 -> 라이다 크기는 '맞음' 이어도 깊이의 '밑이 막힘' 이 막는다)
  - 어긋남이 없고 '가르는 크기' (짧은 변 40 / 61·65, 또는 라이다 다리 간격으로 확정) 가 맞으면 strong -> 인정.
  - 맞지만 가르지 못하는 크기뿐 (긴 변 60 ≈ 식탁 61) 이면 weak -> YOLO 가 클래스를 가르고, fused_conf 를 조금 낮춤.
  - 크기 증거가 하나도 없으면 (깊이·라이다 둘 다 그 물체를 못 잼) -> 인정하지 않음 (unknown, 'no_size_evidence').
"""
import math

import numpy as np

SPEC = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}
TOP_H = {'holder': 0.167, 'table': 0.162}
# 가르는 변: 그 클래스에만 있는 길이 (다른 클래스의 어느 변과도 tol 보다 멀다). holder 0.40, table 0.65 (0.61 은 holder 0.60 과 1 cm)
TOL_SIDE = 0.035     # 잰 변과 클래스 변의 허용 차이 (시뮬 잰 변 오차 중앙 0.3 cm, 90 % 1~2 cm; 실물 깊이로 다시 잴 것)
SHORT_OK = 0.08      # 깊이가 잰 변은 이만큼 짧아도 '안 맞음' 으로 보지 않는다 (실물 DaBai 는 검은 판 끝을 잃어 변이 짧게 나옴:
                     # 11/23 실물 h040 식기함 40 cm 변을 0.333 '양 끝 잼' 으로 냄). 길게 나오는 쪽은 TOL_SIDE 만
TOP_MIN, TOP_MAX = 0.14, 0.184   # 윗면 높이 허용 (깊이 띠 0.115~0.185 안의 95 % 높이). 실물 식기함 0.169~0.177, 시뮬 0.160~0.183,
                                 # 띠보다 높은 물체는 띠 끝(0.183~0.185)에 붙는다 -> 0.184 넘으면 '판보다 높음'. 띠를 넓혀 진짜 높이를 재는 것은 다음 일
LIDAR_Z = 0.12       # 라이다 평면 높이 (바닥 위 m, 리드 실측 11/23 12 cm, 시뮬도 같게)
W = {'strong': 1.0, 'weak': 0.85}


def _fits(L, dims, tol=TOL_SIDE, short=0.0):
    return [i for i, d in enumerate(dims) if -tol - short <= L - d <= tol]


def _discriminating(L, cls, tol=TOL_SIDE):
    """L 이 cls 의 변에 맞고 다른 클래스의 어느 변에도 안 맞으면 True."""
    others = [d for k, v in SPEC.items() if k != cls for d in v]
    return bool(_fits(L, SPEC[cls], tol)) and not any(abs(L - d) <= tol for d in others)


COVER_MIN = 0.7      # 깊이 점 덩어리 폭 / YOLO 상자 폭이 이보다 작으면 깊이가 판 일부만 본 것 -> '양 끝 잰 변' 을 믿지 않음


def depth_coverage(det):
    """깊이 덩어리가 YOLO 상자를 가로로 얼마나 덮나 (YOLO 없으면 1)."""
    g, y = det.get('geom'), det.get('yolo')
    if not g or not y:
        return 1.0
    yb, gp = y['bbox'], g['pix']
    inter = max(0.0, min(yb[2], gp[2]) - max(yb[0], gp[0]))
    return inter / max(1.0, yb[2] - yb[0])


def depth_evidence(det, cls):
    """furniture_cam 검출 하나의 깊이 기하(geom) -> ('strong'|'weak'|'contra'|None, 이유 목록).
    11/23 실물 tbl_now: 식탁 YOLO 상자 384 px 중 깊이 덩어리는 147 px 만 (검은 판 깊이 빠짐) 인데 그 조각을 '양 끝 잰 0.289 m' 로 냄
    -> 덮는 몫이 COVER_MIN 보다 작으면 잰 변을 '보인 만큼(최소 길이)' 로만 쓴다."""
    g = det.get('geom')
    if not g:
        return None, ['depth: 이 물체에 깊이 점 없음']
    cover = depth_coverage(det)
    trust = cover >= COVER_MIN
    dims = SPEC[cls]
    why, level = [], None
    th = g.get('top_h')
    if th is not None and not TOP_MIN <= th <= TOP_MAX:
        return 'contra', [f'depth: 윗면 높이 {th:.3f} m 가 판 높이 ({TOP_MIN}~{TOP_MAX}) 밖']
    if g.get('solid_low') and not g.get('legs'):
        # 식기함·식탁은 종이컵 다리 위 판이라 다리 사이가 비어 보인다. 바닥까지 막힌 넓은 면(0.2 m 넘는 낮은 덩어리)만 있고 다리가 없으면 상자.
        # 라이다(0.12 m)는 판 옆면(판 0.09~0.162 m)에 걸려 상자와 판을 못 가르므로 이 검사는 깊이만 한다.
        return 'contra', ['depth: 밑이 바닥까지 막힘 (다리 사이 빈 곳 없음) -> 상자']
    for s in g['sides']:
        L = s['length']
        if L is None:
            continue
        if s['bounded'] and trust:
            if not _fits(L, dims, short=SHORT_OK):
                return 'contra', [f'depth: 잰 변 {L:.3f} m 가 {cls} {dims} 어느 변과도 안 맞음']
            if _discriminating(L, cls):
                level = 'strong'
                why.append(f'depth: 잰 변 {L:.3f} = {cls} 만의 변')
            elif level is None:
                level = 'weak'
                why.append(f'depth: 잰 변 {L:.3f} 는 맞지만 식기함·식탁을 못 가름')
        elif L > max(dims) + TOL_SIDE:
            return 'contra', [f'depth: 보인 길이만 {L:.3f} m (> {cls} 긴 변 {max(dims)})']
    if level is None:
        why.append('depth: 양 끝을 잰 변 없음' if trust else f'depth: 깊이가 상자의 {cover * 100:.0f} % 만 덮음 -> 잰 변 안 믿음')
    return level, why


# ---------------------------------------------------------------- 라이다
def lidar_features(det_gd):
    """geom_detect.detect() 결과 -> 비교에 쓸 특징 목록 (base_link 좌표 점 + 판정)."""
    F = det_gd['features']
    out = []
    for f in det_gd['feats']:
        pts = []
        if f['how'] == 'legs':
            c = f['cands'][0]
            u = np.array([math.cos(c['yaw']), math.sin(c['yaw'])])
            v = np.array([-u[1], u[0]])
            hx, hy = c['dims'][0] / 2, c['dims'][1] / 2
            pts = [np.asarray(c['center']) + sx * hx * u + sy * hy * v for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        else:
            for li in f['lines']:
                ln = F['lines'][li]
                pts += [ln['p0'], ln['p1']]
        out.append(dict(kind=f['kind'], how=f['how'], sides=f['sides'], ok_kinds=sorted({c['kind'] for c in f.get('ok', [])}),
                        pts=np.array(pts, float)))
    return out


def lidar_evidence_for(feats, cls):
    """한 물체에 걸린 라이다 특징들 -> ('strong'|'weak'|'contra'|None, 이유)."""
    if not feats:
        return None, ['lidar: 이 물체에 걸린 직선·다리 없음']
    dims = SPEC[cls]
    other = 'table' if cls == 'holder' else 'holder'
    level, why = None, []
    for f in feats:
        if f['kind'] == cls and f['how'] in ('side', 'corner', 'legs'):
            level = 'strong'
            why.append(f"lidar: {f['how']} 로 {cls} 확정")
            continue
        if f['kind'] == other and f['how'] in ('side', 'corner', 'legs'):
            return 'contra', [f"lidar: {f['how']} 로 {other} 확정"]
        sd = f['sides']
        exact = [(sd[k][0], sd[k][1]) for k in ('a', 'b') if isinstance(sd, dict) and sd.get(k) is not None]
        for L, ex in exact:
            if ex and not _fits(L, dims, TOL_SIDE + 0.015):
                return 'contra', [f'lidar: 두 끝 잰 변 {L:.3f} m 가 {cls} {dims} 와 안 맞음']
            if not ex and L > max(dims) + TOL_SIDE + 0.015:
                return 'contra', [f'lidar: 보인 길이만 {L:.3f} m (> {max(dims)})']
        if f['kind'] == 'ambiguous' and cls in f['ok_kinds'] and level is None:
            level = 'weak'
            why.append(f"lidar: {f['how']} 애매 ({'/'.join(f['ok_kinds'])})")
    if level is None and not why:
        why.append('lidar: 걸린 특징이 크기를 못 정함')
    return level, why


def project_base(pts_b, T_base_cam, K):
    """base_link 점 (N,3) -> 픽셀 (N,2), 카메라 앞 거리 z."""
    Tinv = np.linalg.inv(T_base_cam)
    pc = np.atleast_2d(pts_b) @ Tinv[:3, :3].T + Tinv[:3, 3]
    fx, fy, cx, cy = K
    z = pc[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        return np.column_stack([fx * pc[:, 0] / z + cx, fy * pc[:, 1] / z + cy]), z


def feats_in_box(feats, box, T_base_cam, K, floor_z, min_overlap=0.5):
    """사진 상자 [u0,v0,u1,v1] 와 가로로 겹치는 라이다 특징 (특징 점을 라이다 높이로 사진에 투영)."""
    out = []
    for f in feats:
        if len(f['pts']) == 0:
            continue
        p3 = np.column_stack([f['pts'], np.full(len(f['pts']), floor_z + LIDAR_Z)])
        uv, z = project_base(p3, T_base_cam, K)
        if (z <= 0.05).any():
            # 일부가 카메라 뒤: 앞에 있는 점만
            keep = z > 0.05
            if keep.sum() < 1:
                continue
            uv = uv[keep]
        u0, u1 = float(np.min(uv[:, 0])), float(np.max(uv[:, 0]))
        inter = max(0.0, min(u1, box[2]) - max(u0, box[0]))
        if inter / max(1.0, min(u1 - u0, box[2] - box[0])) >= min_overlap:
            out.append(f)
    return out


def gate(det, cls, lidar_feats_hit, yolo_conf, decide=0.7):
    """한 검출의 최종 판정. 반환 dict(class, agree, fused_conf, depth_ev, lidar_ev, decided_by, reason)."""
    dl, dw = depth_evidence(det, cls)
    ll, lw = lidar_evidence_for(lidar_feats_hit, cls)
    reason = dw + lw
    if 'contra' in (dl, ll):
        by = [n for n, l in (('depth', dl), ('lidar', ll)) if l == 'contra']
        return dict(cls='unknown', agree=False, fused_conf=0.0, depth_ev=dl, lidar_ev=ll, decided_by=by,
                    reason=[r for r in reason if r.startswith(tuple(by))])
    if 'strong' in (dl, ll):
        lev = 'strong'
    elif 'weak' in (dl, ll):
        lev = 'weak'
    else:
        return dict(cls='unknown', agree=False, fused_conf=round(yolo_conf * 0.5, 3), depth_ev=dl, lidar_ev=ll, decided_by=[],
                    reason=['no_size_evidence'] + reason)
    if lev == 'strong':
        fused = 1 - (1 - yolo_conf) * 0.3 if yolo_conf else 0.8
    else:
        fused = yolo_conf * W['weak']
    by = [n for n, l in (('depth', dl), ('lidar', ll)) if l == lev] + (['yolo'] if yolo_conf else [])
    ok = fused >= decide
    return dict(cls=cls if ok else 'unknown', agree=True, fused_conf=round(fused, 3), depth_ev=dl, lidar_ev=ll, decided_by=by,
                reason=reason if ok else reason + [f'fused_conf {fused:.2f} < {decide}'])
