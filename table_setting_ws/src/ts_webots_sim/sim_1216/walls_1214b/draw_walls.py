import numpy as np,math,cv2,yaml,sys,json
from PIL import Image
a=np.array(Image.open('room_1214b.pgm'));H,W=a.shape;ox,oy,res=8.237,-11.133,0.03
th,tx,ty=np.load('T.npy');c,s=math.cos(th),math.sin(th)
M=yaml.safe_load(open('/home/hyeokshin-kwon/limo_sim_1216/repo/table_setting_ws/src/ts_demo/nav2/maps/furniture_map_1216.yaml'))
X0,X1,Y0,Y1=-2.5,3.0,-3.5,3.5;S=100
img=np.full((int((Y1-Y0)*S),int((X1-X0)*S),3),205,np.uint8)
P=lambda x,y:(int((x-X0)*S),int((Y1-y)*S))
def m(i,j):  # cell -> map
  x,y=ox+(j+.5)*res,oy+(H-i-.5)*res;return c*x-s*y+tx,s*x+c*y+ty
crop=json.load(open('crop.json')) if len(sys.argv)>1 else None
for i in range(H):
  for j in range(W):
    v=a[i,j]
    if v==205:continue
    x,y=m(i,j);col=(255,255,255) if v>200 else (0,0,0)
    cv2.circle(img,P(x,y),2,col,-1)
for k in range(-2,4):cv2.line(img,P(k,Y0),P(k,Y1),(170,170,170),1);cv2.putText(img,'x=%d'%k,P(k+.02,Y0+.05),0,.4,(90,90,90),1)
for k in range(-3,4):cv2.line(img,P(X0,k),P(X1,k),(170,170,170),1);cv2.putText(img,'y=%d'%k,P(X0+.02,k+.02),0,.4,(90,90,90),1)
def box(x,y,yw,w,h,col,t=2):
  pts=[(x+math.cos(yw)*p*w/2-math.sin(yw)*q*h/2,y+math.sin(yw)*p*w/2+math.cos(yw)*q*h/2) for p,q in((1,1),(1,-1),(-1,-1),(-1,1))]
  cv2.polylines(img,[np.array([P(*p) for p in pts])],True,col,t)
for f in M['furniture']:
  box(f['map_x'],f['map_y'],f['map_yaw'],f['w'],f['h'],(0,140,255) if f['id']=='holder' else (255,80,0),3)
hx,hy,hw=M['home_in_map'];cv2.circle(img,P(hx,hy),8,(0,0,255),2);cv2.arrowedLine(img,P(hx,hy),P(hx+.35*math.cos(hw),hy+.35*math.sin(hw)),(0,0,255),2)
if crop:
  if 'showrm' in sys.argv:
    for x,y in json.load(open('removed.json')):cv2.circle(img,P(x,y),3,(0,0,255),-1)
  for w in json.load(open('walls.json')):box(w['x'],w['y'],w['yaw'],w['sx'],w['sy'],(60,170,60),2)
  for mk in crop.get('marks',[]):box(*mk,(255,0,255),1)

cv2.putText(img,'green=sim walls  magenta=marking  red dots=removed (furniture blobs, other LIMO, board, outside)' if 'showrm' in sys.argv else 'green=sim walls (right side open)  magenta=marking',(5,15),0,.4,(0,0,0),1)
cv2.imwrite(sys.argv[2] if len(sys.argv)>2 else 'full.png',img)
