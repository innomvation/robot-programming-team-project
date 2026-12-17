#!/bin/bash
# 11-03 real one-shot from the pick spot (LIMO, Humble): pick the top cup -> swing -> drive 0.48 m holding -> place -> fold.
# No reverse (the LIMO did not reverse straight). Poses are the planned ones for the 11-03 layout (cups.py pick/carry/place
# at pick x 0.6, place x 1.1, table centre (1.2038, -0.3405)); the stand was moved by hand to match the arm.
# Before: soft start + omx_f_follower_ai.launch.py in the container, limo_base running, LIMO at the pick spot.
# 11-03 result: 55.7 s, grasp check 0.419 / 0.413 (>= 0.35), cup placed on the table.
cd "$(dirname "$0")/.." && source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_udp.xml ROBOT_MODE=real REAL_CONFIRMED=1 RIO_ARM_TOPIC=/leader/joint_trajectory RIO_GRIPPER=arm_joint
H="[1.5777, -0.1676, 0.0718, 1.3175, 0.0000]"; G="[1.5777, -0.1495, 0.3382, 1.0330, 0.0000]"; PC="[1.5777, -0.1717, 0.1154, 1.2780, 0.0000]"
SW="[1.2286, -0.1370, 0.0756, 1.2830, 0.0000];[0.8794, -0.1018, 0.0345, 1.2891, 0.0000];[0.5303, -0.0663, -0.0081, 1.2961, 0.0000];[0.1811, -0.0301, -0.0523, 1.3041, 0.0000];[-0.1680, 0.0067, -0.0983, 1.3133, 0.0000];[-0.5171, 0.0444, -0.1463, 1.3237, 0.0000];[-0.8662, 0.0830, -0.1966, 1.3353, 0.0000];[-1.2154, 0.1228, -0.2495, 1.3484, 0.0000];[-1.5645, 0.1640, -0.3054, 1.3631, 0.0000]"
T0=$(date +%s.%N)
echo "== pick"
python3 scripts/arm_seq.py "A 3.0 [1.5777, -0.6, 0.2, 1.0, 0.0] | A 2.0 $H | G 0.60 0 | A 2.0 $G | G 0.30 1.5 0.60 | A 1.2 $H | C 0.35 | A 1.0 $PC | A 3.5 $SW | C 0.35" 2>&1 | grep -v buffer | grep -E "GRASP"
rc=${PIPESTATUS[0]}; [ "$rc" = 0 ] || { echo "STOP: grasp check failed (rc=$rc)"; exit 3; }
echo "== drive"
python3 scripts/drive_distance.py 0.48 0.04 2>&1 | tail -1
rc=${PIPESTATUS[0]}; [ "$rc" = 0 ] || { echo "STOP: drive failed (rc=$rc)"; exit 4; }
echo "== place"
python3 scripts/arm_seq.py "A 2.5 [-1.5645, 0.1950, 0.0499, 0.9768, 0.0000];[-1.5645, 0.4124, 0.1571, 0.6522, 0.0000] | G 0.60 0 | A 1.5 [-1.5645, 0.1950, 0.0499, 0.9768, 0.0000];[-1.5645, 0.1640, -0.3054, 1.3631, 0.0000] | A 2.0 [-1.5645, -0.6, 0.2, 1.0, 0.0] | A 2.5 [0.0, -1.0, 1.3, 0.6, 0.0]" 2>&1 | grep -v buffer | tail -1
rc=${PIPESTATUS[0]}; [ "$rc" = 0 ] || { echo "STOP: place failed (rc=$rc)"; exit 5; }
echo "DONE in $(python3 -c "import time;print(round(time.time()-$T0,1))") s"
