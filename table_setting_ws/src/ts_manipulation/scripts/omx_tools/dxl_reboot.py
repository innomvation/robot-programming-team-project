import time
from dynamixel_sdk import PortHandler, PacketHandler
dev = "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00"
p = PortHandler(dev); ph = PacketHandler(2.0)
assert p.openPort() and p.setBaudRate(1000000)
for i in range(11, 17):
    err, _, _ = ph.read1ByteTxRx(p, i, 70)
    if err:
        c, e = ph.reboot(p, i); print(f"ID{i}: hw_err=0x{err:02x} -> reboot sent (comm={c})")
time.sleep(1.5)
for i in range(11, 17):
    err, _, _ = ph.read1ByteTxRx(p, i, 70); tq, _, _ = ph.read1ByteTxRx(p, i, 64); temp, _, _ = ph.read1ByteTxRx(p, i, 146)
    print(f"ID{i}: hw_err=0x{err:02x} torque={tq} temp={temp}C")
p.closePort()
