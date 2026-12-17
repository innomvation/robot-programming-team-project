"""팔로워 손목(ID 14) 0점 보정 (11-02). 텔레오퍼레이션을 끈 상태에서 컨테이너 안에서 실행.
손목 모터 혼이 약 1.32 rad 돌아간 채 조립돼 있어 Homing Offset +860 틱을 넣는다. EEPROM이라 전원을 꺼도 유지.
사용: python3 dxl_wrist_home.py          # 읽기만
      python3 dxl_wrist_home.py 860      # 쓰기 (ID 14 토크를 끈다 → 손목이 천천히 내려올 수 있음)
"""
import sys, math
from dynamixel_sdk import PortHandler, PacketHandler
F = '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00'
ph = PacketHandler(2.0); port = PortHandler(F)
assert port.openPort() and port.setBaudRate(1000000)
s32 = lambda v: v - (1 << 32) if v >= (1 << 31) else v
rad = lambda p: (p - 2048) * 2 * math.pi / 4096
def show(tag):
    h = s32(ph.read4ByteTxRx(port, 14, 20)[0]); p = s32(ph.read4ByteTxRx(port, 14, 132)[0])
    mn = ph.read4ByteTxRx(port, 14, 52)[0]; mx = ph.read4ByteTxRx(port, 14, 48)[0]
    print(f'{tag}: homing={h} pos={p} ({rad(p):+.2f} rad) limits {mn}..{mx} ({rad(mn):+.2f}..{rad(mx):+.2f})')
show('now')
if len(sys.argv) > 1:
    ph.write1ByteTxRx(port, 14, 64, 0)                      # EEPROM 쓰기는 토크 OFF 필요
    ph.write4ByteTxRx(port, 14, 52, 0); ph.write4ByteTxRx(port, 14, 48, 4095)
    ph.write4ByteTxRx(port, 14, 20, int(sys.argv[1]) & 0xffffffff)
    show('after')   # 범위는 다음 실행 때 omx_f.ros2_control.xacro 값(860..3040)으로 다시 써진다
port.closePort()
