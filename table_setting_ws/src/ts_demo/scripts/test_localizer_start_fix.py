#!/usr/bin/env python3
"""위치 추정 시작 맞춤 시험 (11/28 PPO 세션): 대기 중 눈앞 식기함 기준 위치 맞춤, 식탁으로 180° 판별. python3 test_localizer_start_fix.py"""
import os, sys; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'nav2'))
import sys,math,random; import ts_localizer as tl
W=lambda a: math.atan2(math.sin(a),math.cos(a)); H=(-0.3952,0.8595,0.1728)
def tm(x,y,a): return (H[0]+math.cos(H[2])*x-math.sin(H[2])*y, H[1]+math.sin(H[2])*x+math.cos(H[2])*y, a+H[2])
h=tm(1.6151,-1.7082,0.06805); t=tm(0.884,-3.1998,0.08806)
furn=[dict(kind='holder',center=(h[0],h[1]),yaw=h[2],dims=(0.6,0.4)),dict(kind='table',center=(t[0],t[1]),yaw=t[2],dims=(0.65,0.61))]
hold=(0,{'how':'corner'},dict(kind='holder',center=(1.47,0.94),yaw=math.radians(-89),dims=(0.6,0.4)))   # 21:04 실측
tab=(1,{'how':'side'},dict(kind='table',center=(2.53,-0.20),yaw=0.0,dims=(0.65,0.61)))
c=tl.LocCore({}); o=(1.0,2.0,0.3)
r=[c.start_fix(100+i*2.5,o,[hold,tab],furn) for i in range(3)]
Q=r[-1]; print('실측값: 세 번째에 (%.2f, %.2f, %.0f°)'%(Q[0],Q[1],math.degrees(Q[2])))
assert r[0] is None and r[1] is None and abs(Q[0]-0.25)<0.03 and abs(Q[1]-0.68)<0.03 and abs(math.degrees(Q[2])+77)<2
# 출발 자리가 달라도: 임의의 자세에서 지도대로 보이는 값
def see(P,r,kind,how,dims,yawoff=0.0):
    rel=tl.compose(tl.inv(P),(r['center'][0],r['center'][1],r['yaw']+yawoff)); return (0 if kind=='holder' else 1,{'how':how},dict(kind=kind,center=(rel[0],rel[1]),yaw=rel[2],dims=dims))
random.seed(1); ok=bad=n=0
while n<200:
    P=(random.uniform(-1.5,2.5),random.uniform(-0.2,2.0),random.uniform(-3.14,3.14))
    dh=math.dist(P[:2],furn[0]['center']); dt=math.dist(P[:2],furn[1]['center'])
    if dh>2.5 or dt<dh-0.3 or dh<0.6: continue
    n+=1; c=tl.LocCore({}); obs=[see(P,furn[0],'holder','corner',(0.6,0.4),math.pi*random.randint(0,1)),see(P,furn[1],'table','side',(0.65,0.61))]
    Q=[c.start_fix(100+i,o,obs,furn) for i in range(3)][-1]
    if Q is None: bad+=1
    else: assert math.dist(Q[:2],P[:2])<0.01 and abs(W(Q[2]-P[2]))<0.01, (P,Q); ok+=1
print('임의의 출발 자세 %d개: 정확히 맞춤 %d, 안 맞춤 %d, 틀리게 맞춤 0'%(n,ok,bad))
c=tl.LocCore({}); assert all(c.start_fix(100+i*2.5,(i*0.1,0,0),[hold,tab],furn) is None for i in range(6)); print('움직이는 중이면 안 맞춤 OK')
near=(1,{'how':'side'},dict(kind='table',center=(0.6,0.0),yaw=0.0,dims=(0.65,0.61)))
c=tl.LocCore({}); assert all(c.start_fix(100+i,o,[hold,near],furn) is None for i in range(5)); print('더 가까운 다른 가구가 있으면 안 맞춤 OK')
c=tl.LocCore({}); assert all(c.start_fix(100+i,o,[hold],furn) is None for i in range(5)); print('식탁이 한 번도 안 보이면 안 맞춤 OK')
c=tl.LocCore({}); assert all(c.start_fix(100+i*15,o,[hold,tab],furn) is None for i in range(6)); print('20초 안에 3번이 안 되면 안 맞춤 OK')
