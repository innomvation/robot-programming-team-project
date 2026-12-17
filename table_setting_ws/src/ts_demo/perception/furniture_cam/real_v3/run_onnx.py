import cv2,numpy as np,glob,os,json,base64,sys
M=os.path.expanduser('~/ts_furniture_data/models/furniture_v2_y8.onnx'); N=['holder','table','distractor']; COL=[(0,0,255),(0,200,0),(160,160,160)]
try:
    import onnxruntime as ort; S=ort.InferenceSession(M,providers=['CPUExecutionProvider']); run=lambda x:S.run(None,{S.get_inputs()[0].name:x})[0]; eng='onnxruntime'
except ImportError:
    net=cv2.dnn.readNetFromONNX(M)
    def run(x): net.setInput(x); return net.forward()
    eng='opencv'
def detect(img,conf=0.4):
    h,w=img.shape[:2]; r=min(640/h,640/w); nw,nh=int(round(w*r)),int(round(h*r)); px,py=(640-nw)//2,(640-nh)//2
    c=np.full((640,640,3),114,np.uint8); c[py:py+nh,px:px+nw]=cv2.resize(img,(nw,nh))
    o=run(cv2.dnn.blobFromImage(c,1/255.0,swapRB=True))[0].T
    sc=o[:,4:]; cl=sc.argmax(1); s=sc.max(1); k=s>conf; o,cl,s=o[k],cl[k],s[k]
    B=[[float((x-bw/2-px)/r),float((y-bh/2-py)/r),float(bw/r),float(bh/r)] for x,y,bw,bh in o[:,:4]]
    keep=cv2.dnn.NMSBoxes(B,s.tolist(),conf,0.5)
    return [(N[cl[i]],float(s[i]),B[i]) for i in np.array(keep).reshape(-1)]
def draw(img,D):
    for n,s,(x,y,w,h) in D:
        c=COL[N.index(n)]; cv2.rectangle(img,(int(x),int(y)),(int(x+w),int(y+h)),c,3); cv2.putText(img,f'{n} {s:.2f}',(int(max(x,0))+3,int(max(y,20))+18),0,0.7,c,2)
    return img
paths=open('uniq_list.txt').read().split(); res={}
for i,p in enumerate(paths): res[i]=detect(cv2.imread(p))
json.dump(res,open('pred_v2.json','w'))
cnt={n:sum(any(d[0]==n for d in v) for v in res.values()) for n in N}
print(eng,'| 사진',len(paths),'| 각 분류가 하나라도 잡힌 사진:',cnt)
def sheet(ids,out,cols=4,w=480,h=360):
    rows=(len(ids)+cols-1)//cols; S=np.zeros((rows*h,cols*w,3),np.uint8)
    for k,i in enumerate(ids):
        t=cv2.resize(draw(cv2.imread(paths[i]),res[i]),(w,h)); cv2.putText(t,str(i),(5,h-8),0,0.7,(0,255,255),2); S[(k//cols)*h:(k//cols+1)*h,(k%cols)*w:(k%cols+1)*w]=t
    cv2.imwrite(out,S,[1,85])
# 눈으로 고른 장면: 검은 판(식기함)·흰 판(식탁)이 보이는 것과 안 보이는 것
sheet([0,34,83,124,239,262,265,320, 138,155,159,296,330,338,257,319, 24,164,167,254,309,336,87,212],'pred_check.jpg',cols=4)
g=json.load(open('/tmp/claude-1000/-home-hyeokshin-kwon-rpt-rl-ppo/f6b62770-e0d2-483d-899e-cd4b09cb605a/scratchpad/fuse/cam.json'))
im=cv2.imdecode(np.frombuffer(base64.b64decode(g['jpg']),np.uint8),1); D=detect(im,0.25); cv2.imwrite('pred_today.jpg',draw(im,D))
print('오늘 사진 (기준 0.25):',[(n,round(s,2),[int(v) for v in b]) for n,s,b in D] or '아무것도 못 찾음')
