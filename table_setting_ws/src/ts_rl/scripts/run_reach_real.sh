#!/usr/bin/env bash
# Reach policy on the real LIMO + OMX-F (plan step). ALWAYS run DRY_RUN=1 first; the real run only with the team lead.
# Before the real run, on the LIMO: follower container up (omx_f_follower_ai.launch.py), omx_soft_start.py check
# (ts_manipulation/scripts/omx_tools, docs/setup/limo_omx_teleop.md), arm area clear, hand on the power switch.
# usage: DRY_RUN=1 bash scripts/run_reach_real.sh RUN_DIR [N]
#        bash scripts/run_reach_real.sh RUN_DIR [N]                (asks 'yes' before the first motion)
set -e
PKG=$(cd "$(dirname "$0")/.." && pwd); SIM=$(cd "$PKG/../ts_webots_sim" && pwd)
RUN=$(cd "$1" && pwd); N=${2:-10}
export ROBOT_MODE=real RIO_GRIPPER=${RIO_GRIPPER:-arm_joint}
export RIO_ARM_TOPIC=${RIO_ARM_TOPIC:-/leader/joint_trajectory}                         # omx_f_follower_ai
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-$SIM/config/fastdds_udp.xml}   # Humble <-> Jazzy container
OUT="$RUN/real"; [ "${DRY_RUN:-0}" = 1 ] && OUT="$RUN/real_dry"; mkdir -p "$OUT"
python3 "$PKG/scripts/real_reach.py" "$RUN/policy_np.npz" "$RUN/eval_goals.csv" "$OUT/real.csv" "$N" 2>&1 | tee "$OUT/real.log"
