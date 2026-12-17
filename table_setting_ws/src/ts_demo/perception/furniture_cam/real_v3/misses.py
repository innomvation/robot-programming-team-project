exec(open('evaluate.py').read().split("N={0:'식기함'")[0])
m=YOLO(MODELS['새 v3']); S=[]
for p in imgs:
    P=[(int(c),float(s),*map(float,b)) for r in m.predict(p,conf=0.4,iou=0.5,device=0,verbose=False,agnostic_nms=True) for b,c,s in zip(r.boxes.xyxy.cpu(),r.boxes.cls.cpu(),r.boxes.conf.cpu())]
    for g in gt(p):
        if g[0]==1 and not any(d[0]==1 and iou(g[1:],d[2:])>=0.5 for d in P):
            best=max([(iou(g[1:],d[2:]),d[1]) for d in P if d[0]==1] or [(0,0)]); S.append((p,g,best))
import numpy as np,cv2,os
C=np.zeros((((len(S)+4)//5)*360,5*480,3),np.uint8)
for n,(p,g,b) in enumerate(S):
    im=cv2.imread(p); cv2.rectangle(im,(int(g[1]),int(g[2])),(int(g[3]),int(g[4])),(0,255,255),3); t=cv2.resize(im,(480,360)); cv2.putText(t,f'{os.path.basename(p)[1:5]} IoU {b[0]:.2f}',(5,352),0,0.7,(0,255,255),2)
    C[(n//5)*360:(n//5+1)*360,(n%5)*480:(n%5+1)*480]=t
    print(os.path.basename(p)[1:5],'폭 %d px'%(g[3]-g[1]),'겹침 %.2f'%b[0],end=' | ')
cv2.imwrite('viz/table_misses.jpg',C)
