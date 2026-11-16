# ArUco 마커로 식기함 앞 자리 맞추기 (1단계: 가르치기 + 오차 재기)

담당: 권혁신 (이동·위치 맞추기). 시작 2026-11-16.

**결론:** LIMO 가 식기함 앞(접시 자리 `holder_a`, 컵·수저 자리 `holder_b`)에 섰을 때, 벽의 ArUco 마커를 본체 카메라로 보고
"시범 녹화 때 선 자리"와 몇 cm·몇 도 다른지 잰다. **1단계는 재기만 하고 바퀴는 움직이지 않는다.**
앞뒤 오차와 "마커점 좌우" 오차는 튼튼하게 잴 수 있고, 좌우 이동과 회전을 따로 나눈 값은 흔들림이 크다 (아래 "한계").

- 코드: [`table_setting_ws/src/ts_navigation/scripts/aruco_align.py`](../../table_setting_ws/src/ts_navigation/scripts/aruco_align.py)
  (표준 Python + OpenCV, 1단계는 ROS 불필요)
- 설정: [`table_setting_ws/src/ts_navigation/config/aruco_align.yaml`](../../table_setting_ws/src/ts_navigation/config/aruco_align.yaml)
  (`real` = 실물 LIMO, `sim` = Webots)
- LIMO 에 복사한 곳: `~/ts_aruco/aruco_align.py`, `~/ts_aruco/aruco_align.yaml` (`~/wego_ws` 는 건드리지 않는다)
- 가르친 값 파일: `~/.config/ts_aruco/stations.yaml` (시뮬은 `stations_sim.yaml`)
- 디버그 화면: <http://100.74.196.60:8091/> (Tailscale 주소에만 열림)

## 왜 이 방식인가 (가르치고 되돌아가기, teach & repeat)

ACT(모방학습) 팔 동작은 시범을 찍을 때의 LIMO 위치를 그대로 기억한다. 그래서 LIMO 가 그 자리에서 몇 cm 만 어긋나도 팔이 식기를 놓친다.
지도(Nav2)로 오는 위치 오차는 수 cm 라서, **마지막 몇 cm 는 식기함 바로 앞 벽의 마커로 맞춘다.**

마커 위치를 줄자로 재서 "절대 좌표"를 만드는 대신, 시범 때 자리에 LIMO 를 세우고 그때 카메라에 보인 마커 모습을 저장(teach)한다.
나중에는 지금 보이는 모습과 저장한 모습을 비교(measure)한다. 같은 카메라로 같은 마커를 보고 비교하므로,
카메라 보정값(내부 파라미터)이 조금 틀려도 **오차가 0 에 가까워질수록 그 영향이 함께 0 으로 줄어든다.**
즉 "얼마나 어긋났나"의 크기는 근사이지만, "기준 자리에 왔나(0 인가)"의 판단은 보정 오차에 거의 영향받지 않는다.

## 준비물

| 항목 | 값 |
|---|---|
| 마커 | `DICT_4X4_50`, 검은 네모 실측 한 변 **78 mm**, 흰 여백 필요 |
| ID 0 | 접시 자리 `holder_a` |
| ID 2 | 컵·수저 자리 `holder_b` |
| 카메라 | LIMO 본체 Dabai DC1 컬러 `/dev/video0` (OpenCV 로 1632×1224, **5 fps** 확인 11-16) |

두 자리 모두 LIMO 는 벽을 보고 서고, 마커는 카메라 정면 벽에 붙인다. 마커가 화면 한가운데 근처, 한 변 150 px 이상(약 60 cm 이내)이면 좋다.

## 쓰는 법 (LIMO 에서)

```bash
tailscale ssh wego@100.74.196.60
cd ~/ts_aruco

# 0) 디버그 화면 켜기 (백그라운드, 이미 켜져 있으면 생략). 끄기: kill $(cat /tmp/ts_aruco.pid)
setsid nohup python3 aruco_align.py view > /tmp/ts_aruco_view.log 2>&1 < /dev/null &
#    브라우저: http://100.74.196.60:8091/

# 1) 가르치기: LIMO 를 시범 녹화 때 기준 자리(바닥 테이프)에 세우고, 손을 떼고 멈춘 상태에서
python3 aruco_align.py teach holder_a 0      # 접시 자리, 마커 ID 0
python3 aruco_align.py teach holder_b 2      # 컵·수저 자리, 마커 ID 2

# 2) 재기: 오차를 계속 출력 (Ctrl+C 로 끝, 끝날 때 평균·표준편차 요약)
python3 aruco_align.py measure holder_a
python3 aruco_align.py measure holder_a --duration 10   # 10초 재고 요약

# 3) 기준 없이 마커 상대 위치만 보기
python3 aruco_align.py measure --marker-id 0 --duration 10

# 쓰는 설정 확인
python3 aruco_align.py config
```

- `view` 가 켜져 있으면 `teach`/`measure` 는 카메라를 새로 열지 않고 `view` 에 요청만 보낸다 (카메라는 한 프로그램만 열 수 있다).
  `view` 가 없으면 스스로 카메라를 연다.
- 마커가 안 보이면 터미널에 `안 보임`, 화면에 빨간 `NO MARKER VISIBLE` / `marker IDn NOT VISIBLE` 이 뜬다.
- 화면: 초록 테두리 = 지금 보이는 마커, 옅은 하늘색 면 = 가르친 위치, 글자 = 오차.

### 출력 읽는 법

```
16:20:01  holder_a  앞뒤  +1.2cm(앞으로 더 나감)  마커점좌우  -0.4cm(오른쪽)  | 참고 좌우  +0.8cm 회전  -1.5°  | 꼭짓점차  9.3px  마커 312px  보임
```

| 값 | 뜻 | 믿을 만한가 |
|---|---|---|
| 앞뒤 | + 면 기준보다 앞(벽 쪽)으로 더 나가 있다 | 튼튼함 (마커까지 거리) |
| 마커점좌우 | + 면 마커가 기준보다 오른쪽에 보인다 = **(왼쪽으로 간 양) + (왼쪽으로 돈 각도 × 마커까지 거리)** | 튼튼함 (마커 방향) |
| 참고 좌우, 회전 | 위의 "마커점좌우"를 좌우 이동과 회전으로 나눈 값 (solvePnP 마커 기울기 사용) | 약함 (1~2 cm, 1~3° 흔들릴 수 있음) |
| 꼭짓점차 | 가르친 꼭짓점과 지금 꼭짓점의 평균 거리 (px). 0 이면 완전히 같은 자리 | 튼튼함, 단위가 px |
| 마커 | 마커 한 변 크기 (px) | |

되돌리려면 반대로 움직이면 된다. 터미널 출력은 최근 5 프레임(약 1 초) 이동평균이고, 끝날 때 요약은 평균 내지 않은 원시값이다.

## 가르친 값이 매번 같은지 확인하는 법 (재현성)

"teach 를 할 때마다 값이 달라지지 않을까"는 두 가지로 나눠 잰다.

1. **멈춘 상태에서의 흔들림** (카메라 잡음): LIMO 를 움직이지 않고 `measure holder_a --duration 10` 을 돌려 요약의 표준편차를 본다.
   한 프레임 값의 흔들림이 표준편차이고, teach 는 그 프레임을 `--seconds`(기본 3 초) × 5 fps ≈ **15 장 평균**하므로
   가르친 값의 흔들림은 대략 표준편차 ÷ √15 ≈ ¼ 이 된다. 더 줄이려면 `teach ... --seconds 6`(약 30 장).
2. **같은 자리에서 두 번 가르치기**: LIMO 를 움직이지 않고 이름만 바꿔 두 번 가르친 뒤 비교한다.
   ```bash
   python3 aruco_align.py teach holder_a 0
   python3 aruco_align.py teach holder_a_2 0
   python3 aruco_align.py compare holder_a holder_a_2
   #  holder_a 기준으로 본 holder_a_2: 앞뒤 +0.03 cm, 마커점좌우 -0.02 cm, 꼭짓점 차이 0.15 px | 참고 좌우 ..., 회전 ...
   ```
   여기서 "앞뒤·마커점좌우"가 0.1 cm 안쪽이면 가르치기 자체는 믿을 만하다. teach 출력의 `꼭짓점 흔들림` 이 1.5 px 를 넘으면 경고가 뜬다 (LIMO 가 흔들렸거나 빛이 바뀜).
3. **테이프에 다시 세웠을 때의 차이** (사람이 놓는 오차): LIMO 를 뺐다가 테이프에 다시 세우고 `teach holder_a_3 0` → `compare holder_a holder_a_3`.
   이 값이 "사람이 테이프에 맞춰 세울 때 생기는 오차"이고, 2단계가 줄여야 할 크기다.

`compare` 는 저장된 꼭짓점에서 다시 계산하므로 카메라를 쓰지 않는다 (`view` 가 켜져 있어도 된다).

## 가정한 값과 근거

| 항목 | 값 | 근거 | 상태 |
|---|---|---|---|
| 초점거리 fx (1632×1224) | 1251.8 px (수평 시야각 약 66.2°) | 우리 LIMO 의 Dabai DC1 컬러 camera_info (640×480, fx = fy = 490.9, cx 317.5, cy 217.4; OrbbecSDK 가 낸 값을 `webots_ros2_limo/limo_sensors.py` 에 기록해 둔 것)를 2.55 배 비례 | **가정**: 1632×1224 도 같은 4:3 센서 영역이라고 봄. 공개 사양(다른 Dabai 모델, 판매처 표)은 RGB 수평 약 71° 라 몇 % 차이 가능 |
| 렌즈 왜곡 | 없음 | 보정값 없음 | 가정 |
| 카메라 위치 (회전 중심 기준) | 앞 0.096 m, 오른쪽 0.015 m | 시뮬 LIMO 모델(`LimoOmx.proto`): 카메라 몸체 0.084 m + 렌즈면 0.012 m, 컬러 렌즈는 camera_link 에서 3 cm 오른쪽(Orbbec 드라이버 TF). `wego_ws` limo_description URDF 도 깊이카메라 0.084 m | 가정 (줄자로 확인 필요). 회전 중심 = base_link 도 가정 |
| 마커 크기 | 0.078 m | 실측 | 확인 |

카메라 보정을 하면(체스보드, `camera_calibration`) `--fx` 또는 설정의 `ref_*` 를 바꾸면 된다. 가르친 값은 **꼭짓점 픽셀**로 저장하고
measure 때 지금 설정으로 다시 계산하므로, 설정을 바꿔도 다시 가르칠 필요는 없다.
카메라가 LIMO 회전 중심보다 앞에 있으므로, LIMO 가 제자리에서 돌면 카메라는 옆으로도 움직인다. 이 오프셋을 빼서 "LIMO 중심"의 오차로 바꾼다.

## 한계 (확인한 것과 추측 구분)

- **좌우 이동과 회전을 나누기 어렵다 (시험으로 확인).** 작은 마커 하나를 정면에서 보면, 마커가 기운 정도(원근)로만 회전을 알 수 있는데
  그 신호가 1 px 안쪽이다. 잡음 없는 합성 영상(마커 0.45 m, 한 변 276 px)에서도 1 cm 옆 이동을 "-1.3 cm, 회전 +2.9°"로 잘못 나눈 경우가 있었다.
  반면 앞뒤(0.02 m → 0.0195 m)와 마커점좌우(0.0157 m → 0.0157 m)는 정확했다. 그래서 출력에서 둘을 구분해 보여 준다.
  - 팔이 집는 식기가 마커 가까이 있으면, "마커점"이 맞으면 식기 위치도 거의 맞는다 (남는 오차 ≈ 회전 × 마커와 식기 사이 거리).
  - 회전을 정확히 재려면: 마커 2 개를 좌우로 떨어뜨려 붙이거나, 더 큰 마커, 또는 라이다로 벽 각도를 잰다 (2단계 후보).
- 카메라가 바닥과 수평이고 정면을 본다고 가정한다. 기울어 있어도 같은 카메라로 가르친 값과 비교하므로 대부분 상쇄된다 (추측).
- 1632×1224 에서 카메라가 5 fps 만 낸다 (확인). 1단계에는 충분하지만 2단계 제어는 느리게(저속) 해야 한다.
- 디버그 화면은 Tailscale 경로 상태에 따라 느릴 수 있다 (11-16 데스크탑에서 접속 1~2 초 걸림, LIMO 안에서는 2 ms).

## Webots 시뮬에서 같은 코드로 시험

카메라 입력은 `--source` 로 바꿔 끼운다. 시뮬은 `webots_ros2_limo` 가 실물과 같은 `/camera/color/image_raw`, `/camera/color/camera_info` 를 낸다.

```bash
source /opt/ros/jazzy/setup.bash
python3 aruco_align.py --profile sim view        # 설정 sim 묶음: ros:/camera/color/image_raw + camera_info, 127.0.0.1:8091
python3 aruco_align.py --profile sim teach holder_a 0
python3 aruco_align.py --profile sim measure holder_a
# 직접 지정
python3 aruco_align.py --source ros:/camera/color/image_raw/compressed --camera-info /camera/color/camera_info \
    --marker-size 0.10 --stations ~/.config/ts_aruco/stations_sim.yaml measure holder_a
```

- `ros:` 입력일 때만 `rclpy` 를 import 한다. `sensor_msgs/Image`(bgr8/rgb8/mono8 등)와 `CompressedImage` 를 모두 받는다.
- camera_info 가 오면 그 내부 파라미터(왜곡 포함)를 쓰고, 없으면 실물처럼 근사값을 쓴다.
- 마커 크기·카메라 오프셋·자리 파일·cmd_vel 토픽은 설정의 묶음(`real`/`sim`)마다 따로 둔다. 시뮬 월드에 마커 넣기는 아직 안 했다 (확인 필요).
- 데스크탑에서 합성 영상을 `/test_cam/image_raw`(Image), `.../compressed`, `camera_info` 로 내서 `measure`·`teach` 가 돌아가는 것을 확인했다 (11-16, Jazzy).

## 2단계: 바퀴로 맞추기 (`align`)

```bash
# LIMO 에서 (ROS 2 Humble). 팀장 입회 하에만. 'yes' 를 물어본다
source /opt/ros/humble/setup.bash
python3 aruco_align.py align holder_a              # 바퀴를 움직여 맞춘다
python3 aruco_align.py align holder_a --dry-run    # cmd_vel 을 보내지 않고 출력만 (바퀴 안 움직임)
```

**결론:** 앞뒤와 마커 방향(마커점좌우)은 P 제어로 1 cm 안에 맞춘다. 좌우로 어긋난 것은 "물러나기-비스듬히 돌기-앞으로-되돌기"로
고치는데, 이동 제한(앞뒤 8 cm·회전 15°) 때문에 **약 1.5~2 cm 까지만** 고칠 수 있다. 그보다 크면 멈추고 실패를 알려 BT 가 다시 접근하게 한다.

### 맞추는 순서

1. **다가가기 (P 제어).** 마커점좌우가 0 이 되게 제자리 회전하고(각속도 = 0.8 × 방향 오차), 앞뒤가 0 이 되게 직진·후진한다
   (속도 = 0.6 × 거리 오차). 방향이 3° 넘게 틀리면 직진을 30 % 로 줄여 먼저 돈다. 두 값 모두 튼튼한 값이라 바로 쓴다.
2. **멈추고 판정.** 0.6 s 기다린 뒤 8 프레임(약 1.6 s) 평균. 앞뒤·마커점좌우가 1 cm 안이고 회전이 판정값 안이면 성공.
3. **좌우 고치기 (돌고-가고-돌기).** 1 이 끝났는데 회전이 남아 있다면, 마커점은 맞지만 LIMO 가 마커 둘레로 돌아 있다는 뜻
   (= 좌우로 어긋남). LIMO 는 옆으로 못 가므로(차동 구동) 다음 네 동작으로 옆으로 `gy` 만큼 옮긴다.
   - 뒤로 `b = |gy| / tan α` → `α` 만큼 돌기 → 앞으로 `b / cos α` → `(회전 오차 − α)` 만큼 돌기 → 다시 1 번.
   - `α` 는 14° 부터 5° 까지 줄여 가며, 움직임 총량 제한 안에 드는 첫 값을 쓴다. 예: 좌우 1 cm → 뒤로 4 cm, 14°.
   - 이 네 동작은 명령 시간으로 움직이고(마커 피드백 없음), 끝난 뒤 1 번이 남은 앞뒤·방향을 마커로 다시 맞춘다.
   - 기본 1 번만 한다 (`side_attempts`). 좌우 2 cm 이면 뒤로 8 cm 가 필요해 제한에 걸리므로 실패로 끝난다.

### 안전 (설정 `profiles.real`, 팀장 지시 11-16)

| 항목 | 값 | 어기면 |
|---|---|---|
| 최대 속도 | 직진 0.03 m/s, 회전 0.15 rad/s | 잘라서 보냄 |
| 한 번에 움직이는 총량 (시작 자리 기준, 보낸 명령을 적분) | 앞뒤 8 cm, 좌우 8 cm, 회전 15° | 멈추고 실패. 시작할 때 오차가 이미 이보다 크면 움직이지 않고 실패 |
| 마커 놓침 | 0.5 s | 멈추고 실패 |
| 시간 제한 | 20 s | 멈추고 실패 |
| 끝날 때 | 성공·실패·예외·Ctrl+C 모두 0 속도를 여러 번 보냄 | |
| 허용 오차 | 1 cm, 1° | |

**회전 1° 판정은 지금 측정으로는 못 지킨다 (팀장 결정 필요).** 마커 하나로 잰 회전은 잡음 없는 합성 영상에서도 참값 0° 인데
±1~2.5° 로 나왔다 (가르친 자리에서 1~3 cm 앞일 때 +1.2°, 같은 자리에서 IPPE 두 해 사이 0.9 px 차이). 그래서 1° 로 판정하면
잡음을 따라 좌우 고치기를 하거나 실패한다. 지금은 `yaw_noise_deg: 2.5` 를 두고 회전 판정을 `max(tol_yaw_deg, yaw_noise_deg)` = 2.5° 로 했다.
회전 2.5° 는 마커(0.45 m) 위치에서 좌우 약 2 cm 와 같다. 정밀하게 하려면 마커 2 개(좌우로 떨어뜨림), 더 큰 마커, 라이다 벽 각도 중 하나가 필요하다.

### 시험 (가짜 카메라 + 가짜 cmd_vel, 실물 바퀴 시험은 안 함)

`scripts/fake_marker_robot.py` 가 cmd_vel 을 받아 자세를 적분하고(실제 움직임 = 명령 × 0.85, 미끄럼 흉내), 그 자세에서 본 마커 영상을
1632×1224, 5 fps 로 합성해 `/fake_cam/image_raw` 로 낸다. 데스크탑(Jazzy, `ROS_DOMAIN_ID=77`)에서:

```bash
python3 fake_marker_robot.py --stamped --topic /diffdrive_controller/cmd_vel &
A="--profile sim --source ros:/fake_cam/image_raw --camera-info /fake_cam/camera_info --stations /tmp/st.yaml --bind 127.0.0.1"
python3 aruco_align.py $A teach holder_a 0
ros2 topic pub --once /fake_robot/set std_msgs/msg/String "{data: '0.03 0 0'}"   # 앞 3 cm 로 옮김
python3 aruco_align.py $A align holder_a
```

결과 (11-16, 가짜 로봇이 알려 준 참 오차):

| 시작 (앞, 왼쪽, 회전) | 결과 | 끝난 뒤 참 오차 (앞뒤, 좌우, 회전) |
|---|---|---|
| +3 cm, 0, 0° | 성공 (다가가기만) | +0.7 cm, 0.0 cm, 0.0° |
| −4 cm, +0.5 cm, +3° | 성공 (다가가기만) | −0.7 cm, +0.5 cm, −0.5° |
| +2 cm, −1 cm, −2° | 성공 (다가가기만) | +0.8 cm, −1.0 cm, +1.0° |
| 0, +1 cm, −4° | 성공 (돌고-가고-돌기 1번, 뒤로 6.6 cm·14°) | +0.1 cm, −0.2 cm, +0.5° |
| 0, +2.5 cm, 0° | 실패 "좌우 4.0 cm 를 고치려면 뒤로 15.9 cm… 다시 접근 필요" (움직이지 않음) | 그대로 |
| +10 cm, 0, 0° | 실패 "처음 오차가 너무 큼" (움직이지 않음) | 그대로 |

- 마커를 일부러 가렸을 때(순수 계산 시험) 마지막으로 보인 프레임에서 0.5 s 뒤 "마커를 0.5 s 넘게 놓침" 으로 멈추고 0 속도를 보냈다.
- 셋째 줄처럼 좌우 1 cm·회전 1° 는 "성공"으로 끝난다 (위 회전 판정 2.5°). 좌우 추정이 약해서 2.5 cm 를 4.0 cm 로 본 경우도 있었다.
- 앞뒤가 0.7 cm 남는 것은 허용 오차 1 cm 의 40 % 안쪽에서 명령을 0 으로 하기 때문이다 (`tol_xy_m` 을 줄이면 줄어든다).
- **실물에서 확인할 것:** 0.006 m/s·0.03 rad/s 같은 아주 느린 명령에 LIMO 바퀴가 실제로 도는지(`min_linear`, `min_angular`),
  카메라 지연(5 fps)으로 넘어가지 않는지, 명령 적분과 실제 움직임 차이.

## BT 연결: AlignToStation 액션 서버 (`serve`)

**결론:** `aruco_align.py serve` 가 BT 의 `/ts/align_to_station` 계약(`ts_task_manager/README.md`, PR #45)대로 동작한다.
데스크탑에서 BT(py_bt_ros) + 가짜 서버(맞추기만 빼고) + 이 서버 + 가짜 카메라 로봇으로 성공·실패·취소를 확인했다 (11-16, `ROS_DOMAIN_ID=77`).

| 계약 | 이 서버 |
|---|---|
| goal `station` (`holder_a` / `holder_b` / `tableN_seatM`) | 자리 파일(`stations.yaml`)에서 같은 이름을 찾는다. 마커 ID 는 가르칠 때 저장한 값 |
| result `success`, `distance_error_m`, `angle_error_deg`, `message` | 거리 = √(앞뒤² + 좌우²), 각도 = 회전 (평균값, 모르면 −1). 실패해도 goal 은 SUCCEEDED 로 끝내고 `success=false` + 이유 (가짜 서버와 같은 방식) |
| feedback `state` | `wait` / `approach` / `settle` / `check` / `side` / `settle_side` |
| cancel → 멈춘 뒤 끝 상태 (README "정지 보장") | 즉시 0 속도 → 멈춤 확인(`odom_topic` 이 있으면 속도 0 을 0.2 s, 없으면 0 속도 0.3 s) → CANCELED |
| 한 번에 하나 | 맞추는 중에 온 goal 은 거절 |

```bash
# LIMO (Humble) 호스트에서. ts_interfaces 가 있는 워크스페이스를 source 한 뒤
source /opt/ros/humble/setup.bash && source ~/ts_ws/install/setup.bash
cd ~/ts_aruco && python3 aruco_align.py serve              # 실물: /cmd_vel, /odom
python3 aruco_align.py serve --dry-run                       # cmd_vel 을 보내지 않음 (BT 연결만 확인)
```

`view` 가 이미 카메라를 잡고 있으면 `serve` 는 그 측정값을 HTTP 로 읽는다 (카메라를 새로 열지 않음). BT 쪽은 `config.yaml` 의 `use_align: true` 그대로 쓰면 된다.

### LIMO 에서 ts_interfaces 빌드 (`wego_ws` 는 건드리지 않음)

ts_interfaces 는 아직 PR #45 브랜치(`feature/bt-table-setting`)에만 있다. 합쳐지기 전에는 그 폴더만 복사해 따로 빌드한다.

```bash
# 데스크탑 (저장소에서 feature/bt-table-setting 을 받아 둔 상태)
tar c -C table_setting_ws/src ts_interfaces | tailscale ssh wego@100.74.196.60 'mkdir -p ~/ts_ws/src && tar x -C ~/ts_ws/src'
# LIMO
cd ~/ts_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select ts_interfaces
```

확인 필요: LIMO 에 `colcon` 이 있는지 (11-16 확인하려 했으나 LIMO 가 Tailscale 에서 끊겨 못 봄), 데스크탑 BT(Jazzy) ↔ LIMO 서버(Humble) 사이에
사용자 정의 액션이 통하는지 (배포판이 달라 확인 필요). 안 되면 BT 도 LIMO 쪽에서 돌리거나 같은 배포판으로 맞춘다.

### 시험 결과 (데스크탑, 가짜 카메라 로봇 + BT feature/bt-table-setting e732552)

가짜 로봇은 가짜 Nav2 도착마다 가르친 자리에서 무작위로 (앞뒤 ±3 cm, 좌우 ±0.4 cm, 회전 ±2°) 옮겨진다. 주문 "1 2", 물건 cup.

| 경우 | 설정 | BT 결과 | 서버 기록 |
|---|---|---|---|
| 성공 | 4 자리 모두 가르침 | `맞추기 완료: 거리 오차 0.7~1.9 cm, 각도 −0.1~−2.4°` 4번, `MISSION_DONE 성공 2개, 실패 0개, 27 s` | 시작·정지 4쌍, 모두 다가가기만으로 성공 |
| 실패 | `table1_seat2` 안 가르침 | `Align[seat] 실패: 맞추기 실패 (가르치지 않은 자리)` 3번 → 리플랜 3번 → 컵을 든 채라 BT 규칙대로 중단·사람 호출 | `실패: 가르치지 않은 자리` (움직이지 않음) |
| 취소 | BT 의 맞추기 시간 제한을 1.5 s 로 줄임 | `정지 요청 (시간 초과 1.5 s)` → `실패: … (취소 뒤 멈춤 확인됨, 상태 5)` → 리플랜·작업 포기 → `MISSION_DONE` | `정지 … (취소됨, 멈춤 확인 됨)` 8번. BT 정지 요청부터 서버 정지까지 약 0.4 s |

- "거리 오차"에 약한 값(solvePnP 좌우)이 들어가서 성공이어도 1~2 cm 로 보일 수 있다. 앞뒤·마커점좌우는 1 cm 안이다.
- 시험 순서: `fake_marker_robot.py --stamped --topic /diffdrive_controller/cmd_vel --kick 0.03,0.004,2` → 자리 4개 `teach` →
  `aruco_align.py --profile sim --source ros:/fake_cam/image_raw ... serve` → `MOCK_ONLY=nav,find,pick,place,fold,check mock_servers.py` → `run_bt.sh` → `order.py 1 2`.

### 설계 문서와 다른 점 (팀 확인 필요)

`ts_task_manager/README.md` 와 `AlignToStation.action` 주석은 **마지막 맞추기를 바닥 노란 테이프로 한다 (ADR-9, 11/11)** 고 적혀 있다.
이 서버는 11-16 팀장 지시대로 **벽의 ArUco 마커**로 맞춘다. 식탁 자리(`tableN_seatM`)도 마커를 가르쳐야 쓸 수 있는데, ADR 의 "자리 마커는 쓰지 않는다"(결정 3)와
겹치는지 확인이 필요하다. 문서는 고치지 않았다.
