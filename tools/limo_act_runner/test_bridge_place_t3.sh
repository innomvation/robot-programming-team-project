#!/bin/bash
# T3 (12/03): BT 브리지 경유 IK 놓기 시험. 팔이 움직인다 (로봇은 안 움직임). 전제: BT 가 TS_ARM_BRIDGE_CFG='{"ik_place_objects": [...]}' 로 켜져 있음 (limo_jazzy.sh bt-up 이 아니라 /tmp/start_bt_ik.sh 로).
# 1) 실행기 HTTP 로 접시를 집는다 (T2 와 같음). 2) BT 가 부르는 액션 /ts/place_object 를 base_link 목표 (x -0.0645, y 0.3018 = 팔 축 100°, 0.306 m) 로 보낸다
#    → 브리지 place() → ik_place_objects 에 있으니 실행기 /place → 우리 IK 놓기. 3) 브리지 로그와 팔 상태를 본다.
# 접시가 식탁 위 팔이 닿는 자리에 있어야 한다. 되돌리기: limo_jazzy.sh bt-down; limo_jazzy.sh bt-up (BT 기본) / ~/limo_run/restore_drive_1203.sh (집기·실행기·브리지 파일)
LIMO=wego@100.74.196.60
poll() { for i in $(seq 1 100); do J=$(timeout 30 tailscale ssh $LIMO "docker exec physical_ai_server curl -s -m 5 'http://127.0.0.1:8765/job?id=$1'" 2>/dev/null | grep -v setlocale); case "$J" in *'"state": "done"'*) break;; esac; sleep 3; done; echo "$J" | cut -c1-420; }
post() { timeout 60 tailscale ssh $LIMO "docker exec physical_ai_server curl -s -m 5 -X POST -H 'Content-Type: application/json' -d '$1' http://127.0.0.1:8765/$2" 2>&1 | grep -v setlocale; }
cat > /tmp/t3_place_goal.sh.local <<'INNER'
#!/bin/bash
source /opt/ros/jazzy/setup.bash; source /home/wego/ts_demo/bt/ws/install/setup.bash
export ROS_DOMAIN_ID=53 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
timeout 240 ros2 action send_goal /ts/place_object ts_interfaces/action/PlaceObject "{object: plate, seat: t3_seat, target: {header: {frame_id: base_link}, pose: {position: {x: -0.0645, y: 0.3018, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, task_id: t3place_$(date +%H%M%S)}" 2>&1 | tail -14
INNER
cat /tmp/t3_place_goal.sh.local | timeout 60 tailscale ssh $LIMO 'docker exec -i ts_apps bash -c "cat > /tmp/t3_place_goal.sh; chmod +x /tmp/t3_place_goal.sh"' 2>&1 | grep -v setlocale
echo "== T3-1 집기 (접시, 실행기)"; PID=t3pick$(date +%H%M%S); post "{\"id\":\"$PID\",\"obj\":\"plate\"}" pick; poll $PID
echo "== T3-2 BT 액션 /ts/place_object (base_link 목표)"; timeout 300 tailscale ssh $LIMO 'docker exec -e ROS_DOMAIN_ID=53 ts_apps bash /tmp/t3_place_goal.sh' 2>&1 | grep -v setlocale | cut -c1-230
echo "== 브리지 로그 (ACT> / ACT< / [place])"; timeout 60 tailscale ssh $LIMO 'docker exec ts_apps grep -E "ACT[<>] place|\[place\]" /tmp/ts_arm_bridge.log | tail -6' 2>&1 | grep -v setlocale | cut -c1-230
echo "== 팔 상태"; timeout 60 tailscale ssh $LIMO 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);a=d[\"alarm\"];print(\"q\",[round(v,2) for v in d[\"q\"]],\"g\",round(d[\"g\"],3),\"busy\",d[\"busy\"],\"경보\",a[\"state\"])"' 2>&1 | grep -v setlocale
