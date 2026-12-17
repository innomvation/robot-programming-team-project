import os, re, shutil
p = os.path.expanduser("~/open_manipulator/open_manipulator_bringup/config/omx_l_leader_ai/hardware_controller_manager.yaml")
if not os.path.exists(p + ".orig"): shutil.copy(p, p + ".orig")
s = open(p).read()
# offsets block lists joint1..joint5, gripper_joint_1 in this order (see joints: above it)
m = re.search(r"(offsets:\s*\n(?:\s*-\s*[-0-9.]+\s*\n){5}\s*-\s*)([-0-9.]+)", s)
assert m, "offsets block not found"
s = s[:m.start(2)] + "-0.15" + s[m.end(2):]
open(p, "w").write(s)
print(re.search(r"reverse_joints:[\s\S]*?offsets:\s*\n(?:\s*-\s*[-0-9.]+\s*\n){6}", s).group(0))
