"""Follower soft start (11-02). Run in the container BEFORE omx_ai / omx_f_follower_ai launch.
1) reboots motors that have a hardware error (e.g. Overload) 2) joints resting outside their position limits
(arm folded back by gravity) are moved slowly (3 s) just inside the limit, so the driver's first torque-on
doesn't snap them. Torque is left ON on those joints only (the driver disables/enables at init).
"""
import time, math
from dynamixel_sdk import PortHandler, PacketHandler
F = '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00'
ph = PacketHandler(2.0); port = PortHandler(F)
assert port.openPort() and port.setBaudRate(1000000)
s32 = lambda v: v - (1 << 32) if v >= (1 << 31) else v
rad = lambda p: (p - 2048) * 2 * math.pi / 4096
r1 = lambda i, a: ph.read1ByteTxRx(port, i, a)[0]
r4 = lambda i, a: s32(ph.read4ByteTxRx(port, i, a)[0])
for i in range(11, 17):
    e = r1(i, 70)
    if e:
        ph.reboot(port, i); print(f'ID{i}: hw_err=0x{e:02x} -> reboot'); time.sleep(0.5)
time.sleep(1.0)
MARGIN = 40   # ticks (~3.5 deg) inside the limit
moved = []
for i in (11, 12, 13, 14, 15):
    mode = r1(i, 11); p = r4(i, 132); mn = r4(i, 52); mx = r4(i, 48)
    if mode != 3:      # extended/other modes have no register limit
        print(f'ID{i}: mode {mode}, pos {p} ({rad(p):+.2f}) - skip'); continue
    if mn <= p <= mx:
        print(f'ID{i}: pos {p} ({rad(p):+.2f}) inside {mn}..{mx}'); continue
    goal = mn + MARGIN if p < mn else mx - MARGIN
    ph.write1ByteTxRx(port, i, 64, 0)
    ph.write4ByteTxRx(port, i, 112, 3000)   # Profile Velocity = 3000 ms (time-based profile, drive mode bit 2)
    ph.write4ByteTxRx(port, i, 108, 1000)   # Profile Acceleration = 1000 ms
    ph.write1ByteTxRx(port, i, 64, 1)
    ph.write4ByteTxRx(port, i, 116, goal & 0xffffffff)
    moved.append(i); print(f'ID{i}: pos {p} ({rad(p):+.2f}) outside {mn}..{mx} -> slowly to {goal} ({rad(goal):+.2f})')
if moved:
    time.sleep(3.5)
    for i in moved:
        print(f'ID{i}: now {r4(i,132)} ({rad(r4(i,132)):+.2f}) hw_err=0x{r1(i,70):02x}')
print('errors:', {i: r1(i, 70) for i in range(11, 17)})
# base heading check: leader ID1 vs follower ID11 (both near the front, small difference) - else refuse (exit 2)
fj1 = rad(r4(11, 132)); port.closePort()
L = PortHandler('/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_E2342846503059384C2E3120FF09263F-if00')
assert L.openPort() and L.setBaudRate(1000000)
lj1 = rad(s32(ph.read4ByteTxRx(L, 1, 132)[0])); L.closePort()
print(f'base heading: leader {lj1:+.2f} rad, follower {fj1:+.2f} rad')
import sys
if abs(lj1) > 2.4 or abs(fj1) > 2.4 or abs(lj1 - fj1) > 0.6:
    print('REFUSE: turn both bases to face the front (|angle| < 2.4 rad, difference < 0.6 rad) before starting')
    sys.exit(2)
print('OK to start')
