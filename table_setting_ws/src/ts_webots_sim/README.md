# ts_webots_sim — Webots LIMO + OMX-F (WIP)

Webots LIMO(Jazzy 포팅본) 위에 OMX-F 팔을 단 시뮬. 2026-10-29 가능성 시험, 10-30 주행·팔 폭주 수정.

## 실행 (데스크탑, Jazzy)
```bash
source /opt/ros/jazzy/setup.bash
source ~/webots_ros2_ws/install/setup.bash   # webots_ros2_driver / webots_ros2_control
source ~/limo_ws/install/setup.bash          # webots_ros2_limo (Jazzy 패치, table_setting_ws/patches)
ros2 launch table_setting_ws/src/ts_webots_sim/launch/test_launch.py      # 화면 있음, realtime
WEBOTS_GUI=0 WEBOTS_MODE=fast ros2 launch table_setting_ws/src/ts_webots_sim/launch/test_launch.py   # 화면 없이
```
주행: `/diffdrive_controller/cmd_vel` (TwistStamped). 팔: `/arm_controller/joint_trajectory`. 그리퍼: `/gripper_controller/commands` (Float64MultiArray, [g1, g2]).
LIMO 메시는 교수님 저장소(GitHub raw, Apache-2.0)에서 Webots가 내려받아 캐시하므로 **처음 실행할 때 인터넷이 필요**하다.

## 10-30 수정 (화면 없이 측정, 명령 0.2 m/s × 3 s = 0.6 m)
| | 수정 전 (10-29 상태) | 수정 후 |
|---|---|---|
| `/odom` 이동 거리 | 0.010 m, -0.005 m (거의 안 감) | **0.600 m, 0.600 m, 0.604 m** |
| 바퀴 회전 | 13.31 rad (정상) | 13.33 rad |
| 팔 [0.6,-0.4,0.4,0.3,0] 최종값 | 도달 | 도달 |
| 실행 중 관절 최대값 | 6.28 rad (한계까지 튐) | 0.6 rad |
| "requested position" 한계 경고 | 2133회, 2268회 | 0회 |
| 접촉점 경고 ("10 deepest … 2335 contact points") | 있음 | 없음 |

**원인:** urdf2webots가 팔 링크마다 STL 메시를 그대로 충돌 모양(boundingObject)으로 넣었다. 메시끼리의 접촉이 수천 개 생겨 물리가 불안정해지고, 관절이 한계(±2π)까지 튀면서 컨트롤러가 그 값을 목표로 계속 보냈다(로그의 "too big requested position 24 rad" 등). 로봇이 흔들려 바퀴가 바닥을 제대로 못 밀었다. 그리퍼 두 개의 메시 충돌만 남겨도 다시 폭주했다(경고 6468회, odom -37 m).
**바꾼 것:**
- `protos/OmxFArm.proto`: 팔 링크의 메시 boundingObject 8개 제거 (질량·관성은 유지)
- `worlds/limo_omx_test.wbt`: `basicTimeStep` 4 → **10** (원본 LIMO와 같게. 4에서는 팔 없는 원본 LIMO도 `/odom` 부호가 반대로 나왔다: -0.600 m), 바퀴–바닥 `ContactProperties`(원본 월드와 같음), 시작 높이 0.145 m
- 메시 경로: OMX-F STL은 `protos/meshes/omx_f/`에 복사(Apache-2.0, `NOTICE.md`), LIMO 메시는 교수님 저장소 GitHub raw URL(18 MB라 복사하지 않음)
- `launch/test_launch.py`: 이 폴더 기준 상대경로, `WEBOTS_GUI`·`WEBOTS_MODE` 환경변수

## 10-30 집기 (젓가락) — `scripts/check_grasp.sh`
화면 없이 정해진 순서(위로 → 벌리기 → 내려가기 → 닫기 → 들기 → 3초 유지)를 돌리고 원본 숫자를 출력한다. 젓가락 위치는 월드의 감시용 로봇(`controllers/grasp_probe`, 읽기만 함)이 CSV로 기록한다.
```bash
cd table_setting_ws/src/ts_webots_sim
bash scripts/check_grasp.sh          # ROS_DOMAIN_ID 기본 83, 로그는 /tmp/check_grasp_<pid>
```
성공 기준: 들기 직후와 3초 뒤 모두 젓가락이 3 cm 넘게 올라가 있을 것.

| | 수정 전 (4fc6128 팔: 손가락 충돌 없음) | 수정 후 (2회 실행, 같은 결과) |
|---|---|---|
| 닫은 뒤 그리퍼 | g1=-0.0500, g2=0.0500 (명령값까지 닫힘 = 젓가락 통과) | g1=0.0512, g2=-0.0548 (젓가락에 막혀 멈춤) |
| 젓가락 z (닫기 → 들기 → 3초 뒤) | 0.1100 → 0.1100 → 0.1100 | 0.1100 → 0.1800 → 0.1800 |
| 결과 | `RESULT lift_dz=+0.0000 m hold_dz=+0.0000 m -> FAIL` | `RESULT lift_dz=+0.0700 m hold_dz=+0.0700 m -> PASS` |
| 경고 | total=8 (triangles 2, vertices 5, 기타 1) | total=6 (vertices 5, 기타 1) |
- 남은 경고: vertices 5개는 교수님 저장소 LIMO 메시(본체·바퀴, 10만 정점 이상)라 이 저장소에서 고치지 않았다. 나머지 1개는 젓가락이 "light and oblong"(가볍고 가늘다)이라는 물리 경고로, 실제 무게(8 g)를 유지하려고 그대로 둔다.
- 젓가락은 받침대에 세워 둔 8 g 막대(6×6×210 mm). 집는 자세는 관절값으로 고정(`check_grasp.sh`의 ABOVE/GRASP/LIFT), MoveIt은 쓰지 않았다.

### 바꾼 것
- `protos/OmxFArm.proto`: 손가락(link6, link7) 안쪽 끝에만 Box 충돌 패드(12×6×18 mm), 재질 `finger`. 메시 충돌은 여전히 쓰지 않는다 (폭주). 메시 2개 `castShadows FALSE`.
- `worlds/limo_omx_grasp.wbt`: 젓가락·받침대·감시용 로봇, `finger`–`chopstick` 마찰 2.0. 원래 `limo_omx_test.wbt`는 그대로.
- `launch/test_launch.py`: `WEBOTS_WORLD` 환경변수로 월드 선택.
- **모터 값을 실제 사양으로** (아래 표). 이 값으로도 팔이 목표 자세를 유지했다 (들기 후 joint2=0.4140, joint3=-0.1830, joint4=1.3390, 목표와 같음).

| 관절 | 모터 (ROBOTIS) | maxTorque | maxVelocity |
|---|---|---|---|
| joint1~3 (ID 11~13) | XL430-W250-T | 1.5 N·m (정지 토크 @12 V) | 6.39 rad/s (61 rpm @12 V) |
| joint4, joint5, 그리퍼 (ID 14~16) | XL330-M288-T | 0.52 N·m (정지 토크 @5 V) | 10.8 rad/s (103 rpm @5 V) |
- 정지 토크는 **순간 최대값**이라 실제 연속 출력보다 크다. 팀 측정 전압은 ID 11~13 11.7 V, ID 14~16 5.0 V (12 V보다 약간 낮음).
- 출처: [OMX 제품 페이지](https://www.robotis.us/omx), [XL430-W250](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), [XL330-M288](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)

## 남은 문제 (TODO)
- [x] 그리퍼 충돌 모양 — 손끝 Box 패드로 젓가락 집기 PASS (10-30)
- [ ] 집는 자세가 고정 관절값이다. 젓가락 위치가 바뀌면 다시 맞춰야 한다 → MoveIt/IK 연결
- [ ] 그리퍼 컨트롤러를 OMX 공식과 같은 GripperActionController로 (지금 ForwardCommandController, g1·g2를 따로 명령), mimic 처리
- [ ] 젓가락을 식탁에 **놓기**, 이동하면서 들고 있기는 아직 시험 안 함
- [ ] 팔 장착 위치·높이 실측 (지금 0.06 m 추정)
- [ ] 유하민 식당 맵(.wbt)에 넣기, LIMO 메시 경량화(교수님 저장소 메시)
- [ ] colcon 패키지로 만들기 (`package.xml` 없음)
