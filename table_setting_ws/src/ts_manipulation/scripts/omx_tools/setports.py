import re, os
d = os.path.expanduser("~/open_manipulator/open_manipulator_bringup/launch")
F = "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00"
L = "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_E2342846503059384C2E3120FF09263F-if00"
for fn, port in [("omx_f_follower_ai.launch.py", F), ("omx_l_leader_ai.launch.py", L)]:
    p = os.path.join(d, fn)
    s = open(p).read()
    s2, n = re.subn(r"('port_name',\s*default_value=)'[^']*'", lambda m: m.group(1) + "'" + port + "'", s)
    open(p, "w").write(s2)
    print(fn, "replaced", n)
