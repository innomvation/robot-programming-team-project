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

## 남은 문제 (TODO)
- [ ] **그리퍼 충돌 모양이 없다.** 지금은 젓가락을 집을 수 없다. 손끝에 단순한 Box 충돌 모양을 넣고 마찰을 맞춰야 한다 (메시 그대로는 폭주)
- [ ] 팔 장착 위치·높이 실측 (지금 0.06 m 추정)
- [ ] 그리퍼 컨트롤러를 OMX 공식과 같은 GripperActionController로 (지금 ForwardCommandController), mimic 처리
- [ ] MoveIt 연결 (컨트롤러 이름이 OMX 공식과 같아 재사용 가능성 높음)
- [ ] 유하민 식당 맵(.wbt)에 넣기, 메시 경량화
- [ ] colcon 패키지로 만들기 (`package.xml` 없음)
