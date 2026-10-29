# ts_webots_sim — Webots LIMO + OMX-F (WIP)

Webots LIMO(Jazzy 포팅본) 위에 OMX-F 팔을 단 시뮬. 2026-10-29 가능성 시험, 10-30 주행·팔 폭주 수정.

## 실행 (데스크탑, Jazzy)
- IK로 여러 위치에서 집기: `bash scripts/check_ik_grasp.sh` (약 6분, 위치는 `TRIALS="x,y x,y"`로 바꿀 수 있음). IK만: `python3 scripts/omx_ik.py X Y Z [YAW]` (LIMO 기준 좌표)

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

## 10-30 집기 → 앞으로 이동 → 식탁에 놓기 — `scripts/check_pick_place.sh`
화면 없이 정해진 순서를 돌리고 원본 숫자를 출력한다. 월드는 `worlds/limo_omx_pick_place.wbt` (다른 월드는 그대로).
```bash
cd table_setting_ws/src/ts_webots_sim
bash scripts/check_pick_place.sh       # ROS_DOMAIN_ID 기본 85, 로그는 /tmp/check_pick_place_<pid>
```
순서: 팔을 왼쪽(joint1 = +90°)으로 → 받침대의 젓가락 집기(check_grasp.sh와 같은 자세) → 높이 들기 → 팔을 앞으로 → `/diffdrive_controller/odom`을 보며 0.50 m 전진(Nav2 없음, `scripts/drive_distance.py`, 0.05 m/s, 가감속 0.05 m/s²) → 식탁 위로 내리기 → 넓게 벌리기 → 천천히 들기 → 0.12 m 후진 → 3초 대기.
성공 기준: 이동 중 들고 있음 + 마지막에 식탁 윗면 위(영역 안) + 3초 동안 정지.

**최종 설정 결과 (3회 실행, 3회 PASS):**
```
limo moved (probe): +0.5135 m  (target +0.50 m)         # 실제 이동(감시용 로봇) = odom 0.5139 m
chopstick @lower  x=0.7386 y=-0.0011 z=0.2048 tilt=1.7deg
chopstick @open   x=0.7386 y=-0.0229 z=0.1928 tilt=13.6deg
chopstick @end    x=0.7219 y=-0.1173 z=0.0930 tilt=90.0deg   # 식탁 윗면 0.09 + 반 두께 0.003, 누운 상태
carried while driving: True   on table top: True (z=0.0930, top=0.090, lying)   still for 3 s: True
RESULT -> PASS
warnings: total=6 requested-position=0 contact-points=0 vertices=5 errors=0
```
(2·3회차 끝 위치: x=0.7196 y=-0.1169 / x=0.7196 y=-0.1182, z=0.0930) — 회귀: `check_grasp.sh` PASS (lift_dz=+0.0700 m).

**식탁:** 팀 식탁 80×60 cm(윗면) 그대로, 높이는 아직 안 정해져서 **윗면 0.09 m**로 했다(종이컵 1개 약 8 cm + 상판 1 cm). LIMO 앞 0.67 m부터 시작. 받침대는 LIMO 왼쪽 옆(팔 joint1 +90°).

### 시도와 실패 (순서대로, 원본 숫자)
1. **받침대를 정면에 두었을 때 FAIL:** odom은 0.5136 m인데 실제 이동은 0.2175 m. 팔을 접은 상태에서도 같았다(0.5132 / 0.2175). **원인: LIMO의 IMU 충돌 상자(본체 아래 z=0.045 m)가 받침대(높이 0.055 m)에 걸려 멈췄고, 바퀴는 계속 돌아 odom만 늘었다.** 물체 없는 월드에서는 odom 0.5144 = 실제 0.5144로 미끄러짐이 없었다. → 받침대를 옆으로 옮김(실제 LIMO도 정면 물체에 걸린다).
   - 참고: 앞서 "바퀴 헛돔" 측정은 모두 odom(바퀴 엔코더)만 봤다. odom은 미끄러짐이나 걸림을 알 수 없으므로, 이번부터 감시용 로봇의 실제 위치(`limo moved (probe)`)를 같이 출력한다.
2. **받침대 위치 보정:** joint1 회전축이 팔 바닥보다 11.25 mm 뒤라 옆 위치를 (-0.0096, 0.2413)으로 맞춤(처음 (0.0017, 0.23)에서는 집기 실패, z 0.110 그대로).
3. **놓은 뒤 팔을 먼저 들었을 때:** 벌린 손가락 패드가 젓가락을 끌어올려 물리가 폭주(젓가락 좌표 수백 m). → 넓게 벌리고(0.9 rad) 천천히 들기.
4. **먼저 후진했을 때:** 손가락이 젓가락을 끌어 식탁 밖 바닥으로(z 0.003).
5. **식탁 윗면 충돌이 1 cm 두께일 때:** 쓰러지는 6 mm 젓가락이 10 ms 간격에서 윗면을 뚫고 바닥으로(z 0.003, 2회 중 1회). → 충돌 상자만 4 cm 두께(윗면 높이는 그대로).
6. **손목을 기울여 놓기(joint4 ±0.5):** +0.5는 젓가락이 로봇 쪽으로 6.6 cm 물러남, -0.5는 8 cm 더 들어가지만 기울어진 젓가락 주위에서 손가락을 벌리면 물리 폭주(2회 모두). → 기울이지 않고 세운 채로 놓기(기본값). `PLACE_TILT`로 다시 시험할 수 있다.

## 10-30 IK로 집기 (위치가 바뀌어도) — `scripts/check_ik_grasp.sh`
고정 관절값 대신 **젓가락 위치(x, y, z)에서 관절값을 계산**한다. `scripts/omx_ik.py` (해석적 IK, MoveIt 없이).
- **방식:** joint1로 방향을 맞추고, joint2~4는 평면 2링크 문제로 푼다. 그리퍼는 항상 수직 아래(q2+q3+q4 = π/2), joint5(손목 회전)는 q5 = q1 − yaw로 손가락이 닫히는 방향을 고정한다.
- **치수:** OMX-F URDF(open_manipulator_description omx_f) + `protos/LimoOmx.proto`의 장착 높이 0.06 m(추정). 손끝 기준점은 URDF의 end_effector_link (link5 기준 0.09193, −0.0016, 0).
- **왜 MoveIt이 아니라 해석적 IK:** OMX-F는 수직 그리퍼일 때 닫힌 식으로 풀리고, Webots 컨트롤러와 MoveIt 연결 없이 바로 쓸 수 있어서. MoveIt은 충돌 회피가 필요해지면 붙인다.
- **검증:** `omx_ik.py --selftest`(손으로 맞춘 GRASP·LIFT 자세의 FK→IK 왕복 오차 < 1e-16 m), 그리고 시뮬에서 감시 로봇이 잰 실제 손끝 위치(link5 pose, `DEF LINK5`)와 목표의 차이.
- **시험:** 감시 로봇(`grasp_probe.py`, `TRIAL_XY`)이 받침대와 젓가락을 5곳에 옮겨 놓고, 위(+9 cm) → 벌리기 → 내려가기 → 닫기 → 들기(+7 cm) → 3초 유지. 월드는 `worlds/limo_omx_ik_grasp.wbt`(집기 월드 + `DEF HOLDER`).

| 시도 | 목표 x, y (월드, m) | 계산된 관절값 [q1..q5] | 손끝 오차 (시뮬 측정) | 젓가락 z 닫음 → 들기 → 유지 | 결과 |
|---|---|---|---|---|---|
| 1 | 0.230, −0.0017 | [−0.0004, 0.6651, −0.1229, 1.0286, −0.0004] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 2 | 0.240, 0.050 | [0.2026, 0.7995, −0.3576, 1.1289, 0.2026] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 3 | 0.210, −0.050 | [−0.2154, 0.5549, 0.0678, 0.9481, −0.2154] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 4 | 0.250, −0.060 | [−0.2199, 0.9253, −0.5784, 1.2238, −0.2199] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 5 | 0.200, 0.060 | [0.2837, 0.5107, 0.1437, 0.9165, 0.2837] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
**5 / 5 PASS** (손끝 오차는 모두 dz = −0.4 mm, 나머지 축 ≤ 0.1 mm; 경고 requested-position 0, contact-points 0, errors 0).
회귀: `check_grasp.sh` PASS(lift_dz +0.070 m), `check_pick_place.sh` PASS(odom 0.5136 m, 실제 0.5132 m, 젓가락 식탁 위 z 0.093, 3초 정지).

**실패한 시도 (원본 숫자)**
- 1차: 위 자세를 +5 cm(월드 z 0.212)로 했더니 젓가락 윗끝(z 0.215)보다 낮아서, 다가가는 동안 손가락이 젓가락을 밀었다 → 5/5 FAIL (닫기 전 젓가락 x 0.230→0.221, 기울기 6°). +9 cm로 바꿈(손으로 맞춘 자세와 같은 높이).
- 2차(+9 cm): 1번만 PASS. joint1 ≠ 0인 3·4·5번은 손끝 오차 0.4 mm로 정확했지만, 손가락이 네모난 젓가락을 비스듬히 쥐어서 미끄러졌다(기울기 9~11°, 들어 올림 0 m). q5 = q1 − yaw로 손가락 방향을 맞춰 해결.
- 2차의 (0.26, 0.04)는 위 자세가 닿지 않는다(수직 그리퍼로 y=0에서 x ≤ 0.262). 그래서 (0.24, 0.05)로 바꿨다.

## 10-30 위치 기반 집기 → 이동 → 놓기 (IK) — `scripts/check_ik_pick_place.sh`
모든 팔 자세를 `omx_ik.py`로 계산한다 (고정 관절값 없음). 입력은 젓가락 위치 (cx, cy)와 놓을 위치 (px, py), 둘 다 월드 좌표(LIMO 시작점 = 원점).
- **순서:** 옆 받침대 위 → 벌리기 → 내려가기 → 닫기 → 들기 → 옆 높은 자세 → 앞 높은 자세(운반) → `drive_distance.py`로 D m 전진(odom) → 놓을 곳 위 5 cm → 놓기 높이 → 넓게 벌리기(0.9) → **손가락으로 +y 5 cm 밀기** → 벌린 채 4.3 cm 들기 → 0.12 m 후진 → 앞 높은 자세.
- **놓을 위치 → 로봇 기준 좌표:** 로봇이 아는 위치(odom)로 바꾼다 (직진만 하므로 회전 없음). 시뮬의 참값(감시 로봇)은 평가에만 쓴다.
- **놓기 높이:** 젓가락 아랫끝이 식탁 윗면 +5 mm가 되게 (손끝 → 젓가락 아랫끝 0.1567 m, 집을 때 손끝 z 0.1617, 아랫끝 0.005).
- **손목 방향:** yaw = joint1을 90°로 반올림한 값 → 손목 회전이 최소, 네모 젓가락의 면과 손가락이 평행.
- **놓기 보정 (쓰러짐):** 세워 놓은 젓가락은 놓으면 쓰러져 눕는다. 밀지 않았을 때는 쓰러지는 쪽이 정해지지 않았다(이번 +y 11.7 cm, `check_pick_place.sh`에서는 −y 11.7 cm). 벌린 손가락으로 +y로 5 cm 밀면 항상 +y로 쓰러지고, 누운 젓가락 중심은 놓은 점에서 **+y 11.5 cm, x ±0.0 cm** (2회 같음). 그래서 놓는 점 = 목표 − (0, 0.115) (`FALL_DY`, `NUDGE_DY`).
- **월드:** `worlds/limo_omx_ik_pick_place.wbt` = `limo_omx_pick_place.wbt` + `DEF HOLDER` (감시 로봇이 받침대를 옮길 수 있게). 기존 월드는 바꾸지 않았다.

**결과 (기본 4조합, 화면 없이, 원본 숫자)** — 놓는 점은 목표에서 (0, −0.115)를 뺀 곳
| 시도 | 젓가락 (cx, cy) | 목표 (px, py) | D | 실제 이동 (odom) | 놓기 손끝 오차 | 끝난 젓가락 위치 | 목표 오차 | 결과 |
|---|---|---|---|---|---|---|---|---|
| 1 | −0.0096, 0.2413 | 0.720, 0.000 | 0.50 | 0.5135 (0.5135) | dz −0.4 mm | 0.7240, −0.0002, z 0.093 | 0.4 cm | PASS |
| 2 | 0.030, 0.230 | 0.740, 0.060 | 0.50 | 0.5141 (0.5144) | dz −0.4 mm | 0.7425, 0.0598, z 0.093 | 0.3 cm | PASS |
| 3 | −0.050, 0.220 | 0.700, 0.030 | 0.50 | 0.5127 (0.5130) | dz −0.4 mm | 0.7024, 0.0296, z 0.093 | 0.2 cm | PASS |
| 4 | 0.000, 0.200 | 0.760, 0.080 | 0.55 | **0.5253 (0.5629)** | dz −0.4 mm | 0.7249, 0.0798, z 0.093 | **3.5 cm** | **FAIL** |
**3 / 4 PASS.** 모든 시도에서 들고 이동함, 식탁 위, 3초 정지, 경고 requested-position 0 · contact-points 0 · errors 0.

**실패 원인 (4번):** odom은 0.563 m를 셌는데 실제로는 0.525 m에서 멈췄다. 다시 돌려도 같았다(실제 0.5253, odom 0.5638, 오차 3.6 cm). LIMO 앞바퀴가 식탁 윗면 충돌 상자(z 0.05~0.09, 앞 가장자리 x 0.67)에 걸리는 거리다: 0.525 + 바퀴 위치·반지름 ≈ 0.67. 그래서 **이 식탁에는 LIMO가 x ≈ 0.525보다 더 다가갈 수 없고**, 그 상태에서 바퀴가 헛돌아 odom만 늘었다. 로봇은 odom을 믿고 놓기 때문에 오차가 그대로 놓기 오차가 됐다 (팔·IK 오차는 0.4 mm로 정상). 실제 종이컵 다리 식탁도 윗면이 바퀴 높이와 비슷해서 같은 일이 생길 수 있다 → 식탁 앞 정지 거리를 정하거나 카메라로 식탁을 보고 위치를 보정해야 한다.
**추가 시도 (5번, D=0.50으로 같은 목표):** 놓기 위 자세(+5 cm)의 IK가 "out of reach"로 거부 → 팔을 움직이지 않고 FAIL (젓가락은 손에 든 채). 수직 그리퍼로는 놓을 높이 근처에서 로봇 기준 x ≈ 0.245 m까지만 닿는다.
**놓기 보정을 정한 시도:** 밀기 없음 → +y 11.7 cm (1회), 밀기 5 cm → +y 11.5 cm, x ±0.0 (2회, 목표 (0.720, 0.000)과 (0.740, 0.060)).
회귀: `check_grasp.sh` PASS (lift_dz +0.070 m), `check_pick_place.sh` PASS (odom 0.5138 m, 실제 0.5134 m), `check_ik_grasp.sh` 5/5 PASS.

## 남은 문제 (TODO)
- [x] 그리퍼 충돌 모양 — 손끝 Box 패드로 젓가락 집기 PASS (10-30)
- [x] 집는 자세를 젓가락 위치에서 계산 (해석적 IK, 5곳 5/5 PASS, `check_ik_grasp.sh`, 10-30)
- [x] 놓는 자세도 IK로, 집기→이동→놓기를 위치로 (`check_ik_pick_place.sh`, 10-30)
- [ ] 닿는 범위가 좁다: 수직 그리퍼로 위 자세(+9 cm)는 joint1 기준 반경 약 0.27 m까지. 더 멀면 LIMO가 다가가야 함
- [ ] 카메라로 찾은 젓가락 위치·방향(yaw)을 IK 입력으로 연결, MoveIt(충돌 회피)은 필요할 때
- [ ] 그리퍼 컨트롤러를 OMX 공식과 같은 GripperActionController로 (지금 ForwardCommandController, g1·g2를 따로 명령), mimic 처리
- [x] 집기 → 0.5 m 전진 → 식탁에 놓기 PASS (3/3, `check_pick_place.sh`, 10-30)
- [ ] 놓을 때 젓가락이 쓰러져 눕는다. 지금은 손가락으로 밀어서 쓰러지는 방향(+y)을 정하고 그만큼(11.5 cm) 미리 빼서 놓는다(경험값). 눕혀서 놓는 동작(손목을 눕히기)은 아직
- [ ] odom 오차가 그대로 놓기 오차가 된다 (아래 4번 시도). 식탁·자리 위치를 카메라로 다시 보고 보정해야 함
- [ ] 식탁 높이는 가정값(윗면 0.09 m). 실제 높이가 정해지면 자세 다시 맞추기
- [ ] 손목을 기울여 더 깊이 놓기는 물리 폭주로 실패(얇고 가벼운 젓가락 + 손가락 패드 접촉)
- [ ] 팔 장착 위치·높이 실측 (지금 0.06 m 추정)
- [ ] 유하민 식당 맵(.wbt)에 넣기, LIMO 메시 경량화(교수님 저장소 메시)
- [ ] colcon 패키지로 만들기 (`package.xml` 없음)
