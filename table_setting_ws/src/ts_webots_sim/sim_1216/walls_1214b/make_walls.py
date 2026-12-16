# [시뮬 전용] room_1214b 지도 (~/maps/remap_1214b/room_1214b.pgm, 이 폴더로 복사해 실행) → walls_1214b.json. T.npy = 가구 두 덩어리 맞춤 (회전, 이동). 오른쪽 아래 (P1→P2 바깥) 와 가구·다른 LIMO 덩어리는 뺌
import numpy as np,math,cv2,json,yaml
from PIL import Image
a=np.array(Image.open('room_1214b.pgm'));H,W=a.shape;ox,oy,res=8.237,-11.133,0.03
th,tx,ty=np.load('T.npy');c,s=math.cos(th),math.sin(th)
def m(x,y):return c*x-s*y+tx,s*x+c*y+ty
P1,P2=(2.72,0.05),(1.55,-2.95)   # open side closing line
def side(x,y):return (P2[0]-P1[0])*(y-P1[1])-(P2[1]-P1[1])*(x-P1[0])  # >0 = left of P1->P2 = inside
occ=(a<100).astype(np.uint8)
n,lab,st,_=cv2.connectedComponentsWithStats(cv2.dilate(occ,np.ones((3,3),np.uint8)),8)
big=np.argmax(st[1:,4])+1
keep=np.zeros_like(occ);removed=[]
for i,j in zip(*np.nonzero((lab==big)&(occ>0))):
  x,y=m(ox+(j+.5)*res,oy+(H-i-.5)*res)
  if side(x,y)<-0.05: keep[i,j]=1
  else: removed.append((x,y))
for i,j in zip(*np.nonzero((lab!=big)&(occ>0))): removed.append(m(ox+(j+.5)*res,oy+(H-i-.5)*res))
json.dump(removed,open('removed.json','w'))
keep=cv2.dilate(keep,np.ones((2,2),np.uint8))  # close 1-cell gaps
walls=[];used=np.zeros_like(keep)
for i in range(H):   # greedy rectangles
  j=0
  while j<W:
    if keep[i,j] and not used[i,j]:
      j2=j
      while j2+1<W and keep[i,j2+1] and not used[i,j2+1]: j2+=1
      i2=i
      while i2+1<H and keep[i2+1,j:j2+1].all() and not used[i2+1,j:j2+1].any(): i2+=1
      used[i:i2+1,j:j2+1]=1
      cx,cy=ox+((j+j2)/2+.5)*res,oy+(H-(i+i2)/2-.5)*res;x,y=m(cx,cy)
      walls.append(dict(x=round(x,4),y=round(y,4),yaw=round(th,4),sx=round((j2-j+1)*res,3),sy=round((i2-i+1)*res,3)))
      j=j2+1
    else: j+=1
# closing wall
L=math.dist(P1,P2);pass #walls.append(dict(x=(P1[0]+P2[0])/2,y=(P1[1]+P2[1])/2,yaw=math.atan2(P2[1]-P1[1],P2[0]-P1[0]),sx=L,sy=0.05,close=1))
json.dump(walls,open('walls.json','w'));print(len(walls),'boxes')
M=yaml.safe_load(open('/home/hyeokshin-kwon/limo_sim_1216/repo/table_setting_ws/src/ts_demo/nav2/maps/furniture_map_1216.yaml'))
json.dump({'poly':[P1,P2],'marks':[[f['map_x'],f['map_y'],f['map_yaw'],f['w'],f['h']] for f in M['furniture']]},open('crop.json','w'))
