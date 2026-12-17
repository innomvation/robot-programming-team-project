from dynamixel_sdk import PortHandler, PacketHandler
ports = {"follower": "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00",
         "leader":   "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_E2342846503059384C2E3120FF09263F-if00"}
ph = PacketHandler(2.0)
for name, dev in ports.items():
    p = PortHandler(dev)
    if not p.openPort() or not p.setBaudRate(1000000):
        print(name, "cannot open"); continue
    ids = range(11, 17) if name == "follower" else range(1, 7)
    for i in ids:
        model, c, e = ph.ping(p, i)
        if c != 0:
            print(f"{name} ID{i}: no reply"); continue
        herr, _, _ = ph.read1ByteTxRx(p, i, 70)    # Hardware Error Status
        volt, _, _ = ph.read2ByteTxRx(p, i, 144)   # Present Input Voltage (0.1V)
        temp, _, _ = ph.read1ByteTxRx(p, i, 146)   # Present Temperature
        tq, _, _ = ph.read1ByteTxRx(p, i, 64)      # Torque Enable
        print(f"{name} ID{i}: model={model} hw_err=0x{herr:02x} volt={volt/10:.1f}V temp={temp}C torque={tq}")
    p.closePort()
