import rclpy, time, subprocess
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node("omx_watch"); st = {}
n.create_subscription(JointState, "/leader/joint_states", lambda m: st.__setitem__("L", dict(zip(m.name, m.position))), 10)
n.create_subscription(JointState, "/joint_states", lambda m: st.__setitem__("F", dict(zip(m.name, m.position))), 10)
def errs():
    return int(subprocess.run("grep -c 'Hardware Error Details' /tmp/omx_ai.log", shell=True, capture_output=True, text=True).stdout.strip() or 0)
base = errs(); t0 = time.time(); nxt = 0; J = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
while time.time() - t0 < 40:
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t0 >= nxt and "L" in st and "F" in st:
        L, F = st["L"], st["F"]
        diff = max(abs(L[j] - F[j]) for j in J[:5])
        print(f"{time.time()-t0:3.0f}s max|L-F|={diff:.2f}  " + " ".join(f"{j[-1] if j!='gripper_joint_1' else 'g'}:{L[j]:+.2f}/{F[j]:+.2f}" for j in J), flush=True)
        nxt += 4
        if errs() > base:
            print("!!! NEW HARDWARE ERROR — stopping", flush=True)
            subprocess.run("bash /tmp/omx_stop.sh", shell=True); break
