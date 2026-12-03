#!/bin/bash
# 12/03 시험: IK 놓기 플래그를 켠 BT (원래 run_bt_limo.sh 그대로, 환경 변수만 추가). 끄고 원래대로: limo_jazzy.sh bt-down; limo_jazzy.sh bt-up
unset ROS_LOCALHOST_ONLY
export TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate", "cup", "chopsticks"]}'
MOCK=0 ARM_OFF=0 SKIP_PICK=0 setsid nohup env --default-signal=INT bash /home/wego/ts_demo/bt/run_bt_limo.sh > /tmp/ts_bt.log 2>&1 < /dev/null &
echo $! > /tmp/ts_bt.pid
for i in $(seq 40); do grep -qE '주문|Traceback|Error' /tmp/ts_bt.log && break; sleep 1; done
grep -m1 '=== BT 팔 모드' /tmp/ts_bt.log; tail -n 3 /tmp/ts_bt.log | cut -c1-160
