from ultralytics import YOLO
import os,glob,cv2,numpy as np
MODELS={'기존 v2':os.path.expanduser('~/ts_furniture_data/models/furniture_v2_y8.pt'),'새 v3':os.path.abspath('runs/v3_real1126/weights/last.pt')}
imgs=sorted(glob.glob('dataset_real/images/test/*.jpg'))
def gt(p):
    h,w=cv2.imread(p).shape[:2]; out=[]
    for l in open(p.replace('/images/','/labels/').replace('.jpg','.txt')):
        c,x,y,bw,bh=map(float,l.split()); out.append((int(c),(x-bw/2)*w,(y-bh/2)*h,(x+bw/2)*w,(y+bh/2)*h))
    return out
def iou(a,b):
    x1,y1,x2,y2=max(a[0],b[0]),max(a[1],b[1]),min(a[2],b[2]),min(a[3],b[3]); I=max(0,x2-x1)*max(0,y2-y1)
    U=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-I; return I/U if U else 0
N={0:'식기함',1:'식탁'}; preds={}
for name,w in MODELS.items():
    m=YOLO(w); preds[name]={p:[(int(c),float(s),*map(float,b)) for b,c,s in zip(r.boxes.xyxy.cpu(),r.boxes.cls.cpu(),r.boxes.conf.cpu()) if int(c)<2]
                           for p in imgs for r in m.predict(p,conf=0.25,iou=0.5,device=0,verbose=False,agnostic_nms=True)}
for conf in (0.4,0.6):
    print(f'=== 점수 기준 {conf} | 시험 사진 {len(imgs)}장')
    for name in MODELS:
        S={c:dict(n=0,ok=0,swap=0,miss=0,false=0) for c in N}; nobg=0; nbg=0
        for p in imgs:
            G=gt(p); P=sorted([d for d in preds[name][p] if d[1]>=conf],key=lambda d:-d[1]); used=set()
            for g in G:
                S[g[0]]['n']+=1; best=None
                for k,d in enumerate(P):
                    v=iou(g[1:],d[2:])
                    if k not in used and v>=0.5 and (best is None or v>best[1]): best=(k,v)
                if best is None: S[g[0]]['miss']+=1
                else: used.add(best[0]); S[g[0]]['ok' if P[best[0]][0]==g[0] else 'swap']+=1
            for k,d in enumerate(P):
                if k not in used: S[d[0]]['false']+=1
            if not G: nbg+=1; nobg+=bool(P)
        print(f' [{name}]')
        for c,v in S.items(): print(f"   {N[c]}: 실제 {v['n']}개 중 맞음 {v['ok']} | 반대 이름 {v['swap']} | 못 찾음 {v['miss']} || {N[c]}라고 했는데 그 자리에 가구 없음 {v['false']}")
        print(f'   가구 없는 사진 {nbg}장 중 가구를 있다고 한 사진 {nobg}장')
def sheet(name,ids,out):
    S=np.zeros((4*360,4*480,3),np.uint8)
    for n,p in enumerate(ids[:16]):
        im=cv2.imread(p)
        for c,s,x1,y1,x2,y2 in [d for d in preds[name][p] if d[1]>=0.4]:
            col=(0,0,255) if c==0 else (0,220,0); cv2.rectangle(im,(int(x1),int(y1)),(int(x2),int(y2)),col,3); cv2.putText(im,f"{'holder' if c==0 else 'table'} {s:.2f}",(int(x1)+4,int(max(y1,22))+20),0,0.8,col,2)
        t=cv2.resize(im,(480,360)); cv2.putText(t,os.path.basename(p)[1:5],(5,352),0,0.7,(0,255,255),2); S[(n//4)*360:(n//4+1)*360,(n%4)*480:(n%4+1)*480]=t
    cv2.imwrite(out,S,[1,85])
pick=[f'dataset_real/images/test/f{i:04d}.jpg' for i in (239,257,258,265,270,283,285,289,296,319,320,330,338,303,309,252)]
sheet('새 v3',[p for p in pick if p in imgs],'viz/test_v3.jpg')
import json,base64
g=json.load(open('/tmp/claude-1000/-home-hyeokshin-kwon-rpt-rl-ppo/f6b62770-e0d2-483d-899e-cd4b09cb605a/scratchpad/fuse/cam.json'))
im=cv2.imdecode(np.frombuffer(base64.b64decode(g['jpg']),np.uint8),1)
for name,w in MODELS.items():
    r=YOLO(w).predict(im,conf=0.25,device=0,verbose=False)[0]; print('오늘 사진(식탁 1개, 기준 0.25)',name,':',[(r.names[int(c)],round(float(s),2),[int(v) for v in b]) for b,c,s in zip(r.boxes.xyxy,r.boxes.cls,r.boxes.conf)] or '없음')
    cv2.imwrite('viz/today_%s.jpg'%('v3' if 'v3' in name else 'v2'),r.plot())
