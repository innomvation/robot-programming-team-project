"""쥠 판정: 기준점 테두리 (12/16 리드). 젓가락·컵 = 가운데 기준점들 (x 140~200) 에서 줄별 왼쪽 테두리, 접시 = 오른쪽 아래 꼭지 ~ 오른쪽 위 대각선 띠의 왼쪽 테두리.
최근 WIN 장에서 대비가 충분한 줄의 테두리가 TOL px 안으로 같은 자리면 held. 배경이 안 움직이면 (grip_recorder 의 bg_pct < BG_MIN) 판정 안 함."""
# 12/16 리드 2차: 테두리 = 기준점에서 가장 가까운 강한 꺾임 (흑백, 6 px 차이 20 이상). 젓가락은 물린 점을 축으로 기울어 (실물 약 25 px)
#   기준점 왼쪽 30 px 안에 테두리가 WIN 장 내내 있는 줄이 5 줄 이상이면 쥠 (loose). 접시 띠·컵은 ±6 px 그대로
import cv2,numpy as np
ROWS=list(range(20,240,20)); CON=25; EDGE=20; TOL=6; WIN=4; MIN_ROWS=4; FRAC=0.6
SEEDS=(140,160,180,200)
def feats(img):
    g=cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img,(320,240)),cv2.COLOR_BGR2GRAY),(7,7),0).astype(int)
    cen={sx:[] for sx in SEEDS}; band=[]
    for r in ROWS:
        line=g[r]
        # 가운데 기준점들 (젓가락·컵, 손가락 사이): 기준점과 양옆 배경의 중간 = 테두리, 왼쪽 테두리 위치
        # 12/16 리드: 테두리 = 밝기가 가장 크게 꺾이는 자리 (양옆 배경 평균과 비교하면 왼쪽 검정·오른쪽 바닥이 섞여 빨간 포장 테두리를 놓쳤다)
        d=np.abs(line[6:]-line[:-6])                 # 6 px 사이 밝기 차이 (흑백)
        for sx in SEEDS:
            seg=d[max(0,sx-110):sx]                  # 기준점 왼쪽 110 px 안에서, 기준점에서 가장 가까운 강한 꺾임 (배경 물체 경계보다 먼저 만나는 쪽)
            idx=np.where(seg>=EDGE)[0]
            cen[sx].append(max(0,sx-110)+int(idx.max())+3 if len(idx) else None)
        # 오른쪽 띠 (접시: 오른쪽 아래 꼭지 ~ 오른쪽 위 대각선): x 180~319 에서 배경보다 밝은 띠의 왼쪽 테두리
        bgl=np.median(line[:150]); pk=line[180:].max()
        if pk-bgl>CON:
            band.append(int(np.where(line[180:]>(bgl+pk)/2)[0].min())+180)
        else: band.append(None)
    return cen,band
LOOSE_ROWS=5
LOOSE=30   # 젓가락: 물린 점을 축으로 기울어도 (12/16 15:34 실물 약 25 px) 테두리가 기준점 근처에 계속 있으면 쥠
def present(hist, sx):
    """가운데 기준점 sx 의 줄별 테두리가 WIN 장 내내 기준점 왼쪽 LOOSE px 안에 있는 줄 수, 셀 수 있는 줄 수."""
    ok=n=0
    for i in range(len(ROWS)):
        v=[h[i] for h in hist]
        n+=1; ok+=all(x is not None and sx-LOOSE-10<=x<sx for x in v)
    return ok,n

def stable(hist):
    """hist: 최근 WIN 장의 줄별 위치 목록. (안정 줄 수, 쓸 수 있는 줄 수)"""
    ok=n=0
    for i in range(len(ROWS)):
        v=[h[i] for h in hist]
        if any(x is None for x in v): continue
        if all(x==180 for x in v): continue          # 띠가 왼쪽 끝 (180) 에 붙음 = 띠 아님
        n+=1; ok+= (max(v)-min(v))<=TOL
    return ok,n
def judge(F):
    """F: 최근 WIN 장의 feats. 'held'·'empty' 와 근거."""
    out={}
    for sx in SEEDS:
        out['center%d'%sx]=stable([f[0][sx] for f in F])
    out['band']=stable([f[1] for f in F])
    loose=max((present([f[0][sx] for f in F],sx) for sx in SEEDS), key=lambda t:t[0])
    out['loose']=loose
    held=any(n>=MIN_ROWS and ok>=FRAC*n for k,(ok,n) in out.items() if k!='loose') or out['loose'][0]>=LOOSE_ROWS
    return ('held' if held else 'empty'),out
