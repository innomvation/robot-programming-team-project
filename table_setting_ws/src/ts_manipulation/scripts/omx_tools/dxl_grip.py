import math
from dynamixel_sdk import PortHandler, PacketHandler
dev = "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00"
p = PortHandler(dev); ph = PacketHandler(2.0)
assert p.openPort() and p.setBaudRate(1000000)
pos, _, _ = ph.read4ByteTxRx(p, 16, 132)
if pos > 0x7FFFFFFF: pos -= 1 << 32
off, _, _ = ph.read4ByteTxRx(p, 16, 20)   # Homing Offset
if off > 0x7FFFFFFF: off -= 1 << 32
mn, _, _ = ph.read4ByteTxRx(p, 16, 52); mx, _, _ = ph.read4ByteTxRx(p, 16, 48)
print(f"ID16 present={pos} ticks  -> {(pos-2048)*2*math.pi/4096:+.3f} rad (center 2048)  homing_offset={off}  limits(min/max)={mn}/{mx}")
p.closePort()
