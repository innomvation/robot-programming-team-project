"""모터 설정·상태 읽기(info) / ID 14 토크 끄고 손으로 돌린 범위 기록(watch 초). 텔레오퍼레이션 끈 상태에서.
사용: python3 dxl_probe.py info | python3 dxl_probe.py watch 60"""
import sys, time, math
from dynamixel_sdk import PortHandler, PacketHandler
F='/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00'
L='/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_E2342846503059384C2E3120FF09263F-if00'
mode=sys.argv[1]
ph=PacketHandler(2.0)
def s32(v): return v-(1<<32) if v>=(1<<31) else v
def s16(v): return v-(1<<16) if v>=(1<<15) else v
def rad(p): return (p-2048)*2*math.pi/4096
def rd(port,i,a,n):
    f={1:ph.read1ByteTxRx,2:ph.read2ByteTxRx,4:ph.read4ByteTxRx}[n]
    v,r,e=f(port,i,a); return v if r==0 else None
def info(path,name):
    port=PortHandler(path); port.openPort(); port.setBaudRate(1000000)
    print('==',name)
    for i in range(0,30):
        m,r,e=ph.ping(port,i)
        if r!=0: continue
        g=lambda a,n: rd(port,i,a,n)
        mx,mn,ho=g(48,4),g(52,4),g(20,4)
        print(f'ID{i} model{m} mode={g(11,1)} drive={g(10,1)} homing={s32(ho)} min={mn}({rad(mn):+.2f}) max={mx}({rad(mx):+.2f}) curlim={g(38,2)} torque={g(64,1)} hwerr={g(70,1)} temp={g(146,1)} pos={s32(g(132,4))}({rad(s32(g(132,4))):+.2f}) cur={s16(g(126,2))}')
    port.closePort()
if mode=='info':
    info(F,'follower'); info(L,'leader')
elif mode=='watch':
    port=PortHandler(F); port.openPort(); port.setBaudRate(1000000)
    ph.write1ByteTxRx(port,14,64,0)   # torque off ID14 only
    lo,hi=9e9,-9e9; t0=time.time()
    while time.time()-t0<float(sys.argv[2]):
        p=s32(rd(port,14,132,4) or 0); lo=min(lo,p); hi=max(hi,p)
        print(f'{time.time()-t0:5.1f}s pos={p} ({rad(p):+.2f} rad)  range so far {rad(lo):+.2f} .. {rad(hi):+.2f}', flush=True)
        time.sleep(0.5)
    print(f'FINAL ID14 range {lo}..{hi} = {rad(lo):+.2f} .. {rad(hi):+.2f} rad')
