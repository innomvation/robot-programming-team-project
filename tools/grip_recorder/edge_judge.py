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
    g5=cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img,(320,240)),cv2.COLOR_BGR2GRAY),(5,5),0).astype(int)
    return cen,band,g5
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
    gs=[f[2] for f in F]
    out['rim']=(rim_held(gs),RIM_MIN)                 # 접시: 오른쪽 구역 꺾임 위치 고정 수
    out['obj']=(cup_held(gs),OBJ_MIN)                 # 컵: 물체 면 양쪽 테두리 고정 줄 수
    held=(any(n>=MIN_ROWS and ok>=FRAC*n for k,(ok,n) in out.items() if k in ('band',) or k.startswith('center'))
          or out['loose'][0]>=LOOSE_ROWS or out['rim'][0]>=RIM_MIN or out['obj'][0]>=OBJ_MIN)
    return ('held' if held else 'empty'),out


# ---- 12/16 저녁 리드: 밝기 값이 아니라 꺾임 '위치'만 (밝은 바닥 16:08·16:22 접시 놓침 수정) ----
RIM_MIN=12   # 접시 쥠 창 13~84 (림이 구석에만 보이는 16:43 은 13~18), 움직이는 빈손 최대 7 (12/16 기록 15 판)
OBJ_MIN=4    # 컵: 아래쪽 기준점, 쥔 컵 4~5 줄 (흔들림), 빈손 0

RROWS=list(range(10,240,10))
def rim_edges(g, x0=170, EDGE=20):
    """오른쪽 구역(x>=170) 줄마다 밝기 꺾임 위치들 (6 px 차이 20 이상, 같은 꺾임은 하나로). 밝기 값이 아니라 위치만 씀."""
    out=[]
    for r in RROWS:
        line=g[r]; d=line[x0+6:]-line[x0:-6]; xs=[]
        for i in np.where(np.abs(d)>=EDGE)[0]:
            x=x0+int(i)+3; sg=int(np.sign(d[i]))
            if xs and x-xs[-1][0]<=6 and xs[-1][1]==sg: continue
            xs.append((x,sg))
        out.append(xs)
    return out
def rim_held(gs, TOL=6):
    """4 장 내내 같은 방향 꺾임이 ±TOL 안에 있는 (줄, 꺾임) 수"""
    E=[rim_edges(g) for g in gs]; ok=0
    for i in range(len(RROWS)):
        for x,sg in E[-1][i]:
            if all(any(abs(x-x2)<=TOL and sg==s2 for x2,s2 in e[i]) for e in E[:-1]): ok+=1
    return ok


OROWS=list(range(10,240,10))
def obj_seg(g, x0=110, x1=230, TOL=22):
    """줄마다 가운데 구간에서 가장 밝은 점(흰 컵·젓가락 위)을 기준점으로, 좌우로 기준 밝기와 TOL 안인 데까지 = 물체 폭.
    흐린 테두리도 '밝기가 물체 면에서 벗어나는 곳'으로 끊는다 (꺾임 크기에 의존하지 않음)."""
    out=[]
    for r in OROWS:
        line=g[r]; sx=x0+int(np.argmax(line[x0:x1])); ref=np.median(line[max(0,sx-3):sx+4])
        L=sx
        while L>0 and abs(line[L-1]-ref)<TOL: L-=1
        R=sx
        while R<319 and abs(line[R+1]-ref)<TOL: R+=1
        out.append((L,R) if 8<=R-L<=300 else None)
    return out

def obj_held(gs, TOL=8):
    S=[obj_seg(g) for g in gs]; ok=0
    for i in range(len(OROWS)):
        v=[s[i] for s in S]
        if any(x is None for x in v): continue
        ok+=(max(a for a,b in v)-min(a for a,b in v)<=TOL and max(b for a,b in v)-min(b for a,b in v)<=TOL)
    return ok

def cup_seg(g, TOL=22):
    """12/16 리드: 컵 기준점 = 화면 아래쪽(y 200~235, 그리퍼가 무는 쪽)에서 세로 평균이 가장 밝은 열.
    그 열에서 줄마다 좌우로 물체 면을 넓히고, 아래에서부터 끊기지 않고 이어진 줄만 컵으로 본다 (위쪽 밝은 바닥 제외)."""
    col=g[200:236,40:300].mean(0); sx=40+int(np.argmax(np.convolve(col,np.ones(15)/15,'same'))); out=[None]*len(OROWS); on=True
    for i in range(len(OROWS)-1,-1,-1):
        line=g[OROWS[i]]; ref=np.median(line[max(0,sx-3):sx+4]); L=R=sx
        while L>0 and abs(line[L-1]-ref)<TOL: L-=1
        while R<319 and abs(line[R+1]-ref)<TOL: R+=1
        ok=40<=R-L<=300 and ref>90
        if not ok: on=False
        out[i]=(L,R) if (ok and on) else None
    return out
def cup_held(gs, TOL=8):
    S=[cup_seg(g) for g in gs]; ok=0
    for i in range(len(OROWS)):
        v=[s[i] for s in S]
        if any(x is None for x in v): continue
        ok+=(max(a for a,b in v)-min(a for a,b in v)<=TOL and max(b for a,b in v)-min(b for a,b in v)<=TOL)
    return ok


def overlay(F, img, verdict=''):
    """판정 선 그림 (20 px 간격). 접시 = 오른쪽 구역 고정 꺾임 사이, 컵 = 아래 기준점 물체 면, 젓가락 = 기준점 왼쪽 테두리.
    초록 = 4 장 연속 같은 자리, 빨강 선 = 그 사이 물체."""
    v = cv2.resize(img, (320, 240)); gs = [f[2] for f in F]
    Ed = [rim_edges(g) for g in gs]
    cv2.line(v, (170, 0), (170, 239), (255, 200, 0), 1)
    for i, r in enumerate(RROWS):
        if r % 20:
            continue
        st = [x for x, sg in Ed[-1][i] if all(any(abs(x - x2) <= 6 and sg == s2 for x2, s2 in e[i]) for e in Ed[:-1])]
        if st:
            L = min(st); R = max(st) if len(st) > 1 else 319
            cv2.line(v, (L, r), (R, r), (0, 0, 255), 2); cv2.circle(v, (L, r), 4, (0, 255, 0), -1); cv2.circle(v, (R, r), 4, (0, 255, 0), -1)
    S = [cup_seg(g) for g in gs]
    for i, r in enumerate(OROWS):
        if r % 20 or S[-1][i] is None:
            continue
        vv = [q[i] for q in S]
        if None in vv or max(a for a, b in vv) - min(a for a, b in vv) > 8 or max(b for a, b in vv) - min(b for a, b in vv) > 8:
            continue
        L, R = S[-1][i]; cv2.line(v, (L, r), (R, r), (255, 0, 255), 2); cv2.circle(v, (L, r), 4, (0, 255, 0), -1); cv2.circle(v, (R, r), 4, (0, 255, 0), -1)
    sx = max(SEEDS, key=lambda q: present([f[0][q] for f in F], q)[0])
    for i, r in enumerate(ROWS):
        x = F[-1][0][sx][i]
        if x is not None and all(f[0][sx][i] is not None and sx - LOOSE - 10 <= f[0][sx][i] < sx for f in F):
            cv2.circle(v, (x, r), 4, (0, 255, 255), -1)
    cv2.rectangle(v, (0, 0), (319, 20), (0, 0, 0), -1)
    cv2.putText(v, verdict or '-', (4, 15), 0, 0.5, (0, 255, 255), 1)
    return v
