# ts_sim

Sprint 01 "집기 → 식탁까지 이동 → 놓기" 데모용 Gazebo 시뮬. **진짜 LIMO 모델이 아니라** LIMO 크기(32×22cm) 받침대에 차동 바퀴와 OMX-F 팔을 단 간이 모델이다.

```bash
ros2 launch ts_sim mobile_omx_gazebo.launch.py              # 창 없이: gz_extra:=-s
ros2 run ts_sim drive --ros-args -p mode:=turn -p value:=1.5708 -p use_sim_time:=true
ros2 run ts_sim drive --ros-args -p mode:=forward -p value:=1.0 -p use_sim_time:=true
```

- 모델: `urdf/ts_mobile_omx.urdf.xacro`. 팔 받침 `link0`을 뿌리로 두고 받침대를 그 자식으로 붙였다 → OMX MoveIt 설정(SRDF의 `world → link0`)을 고치지 않고 쓴다.
- 팔 컨트롤러 이름은 OMX 공식과 같다 (`arm_controller`, `gripper_controller`).
- 월드: `worlds/ts_demo_world.sdf` (수저통 받침·낮은 식탁은 자리표시용, 송우주 팔 월드로 교체 예정)

## 확인 (2026-10-28, 팀장 데스크탑, 창 없이)
- 모델 스폰, 컨트롤러 3개 활성, `/odom` 확인
- 회전 90° → 1m 직진 → 회전 -90°: odom 기준 (0.01, 1.00)에 도착, **실제 위치는 (-0.27, 0.96)** → 바퀴 미끄럼으로 약 27cm 오차. **튜닝 필요** (바퀴 마찰, 회전 속도)

## 바퀴 튜닝 (2026-10-28, `feature/ts-sim-wheel-tuning`) — **해결: 오차 27cm → 0.4cm**
위 27cm 오차를 줄이려고 바꾼 값. 노트북(Humble)에서 만들어서 **아직 시뮬로 돌려보지 않았다.**

| 바꾼 것 | 전 → 후 | 이유 |
|---|---|---|
| 물리 계산 간격 (`ts_demo_world.sdf`) | 5ms → **1ms** (갱신 500 → 1000Hz) | 이름은 `1ms`인데 값이 5ms였음. 간격이 크면 바퀴 접촉이 거칠게 계산돼 미끄럼 |
| 바퀴 마찰 `wheel_mu` | 1.0 → **1.5** | 덜 미끄러지게 |
| 바퀴 접촉 `kp`/`kd`/`minDepth` | 없음 → 1e6 / 100 / 0.001 | 바퀴가 바닥에 파묻히거나 튀지 않게 |
| 보조바퀴(캐스터) 높이 `caster_gap` | 땅에 닿음 → **2mm 띄움** | 4점 접촉이면 무게가 캐스터로 빠져 구동 바퀴가 헛돔 |
| 회전 속도 `turn_speed` (drive.py 기본값) | 0.6 → **0.3 rad/s** | 제자리 회전할 때 미끄럼 줄이기 |

확인 방법 (데스크탑):
```bash
ros2 launch ts_sim mobile_omx_gazebo.launch.py   # 다른 터미널에서
cd table_setting_ws/src/ts_sim && bash scripts/check_drift.sh   # odom vs 실제 위치 출력, 목표 오차 5cm 이하
```
안 줄면: `wheel_mu`를 2.0으로, `turn_speed`를 0.2로 더 낮춰 보거나, 데모는 Gazebo 실제 위치(정답 위치)를 써서 이동하는 방법으로 우회.

### 데스크탑 측정 결과 (2026-10-28, Jazzy, `gz_extra:=-s`)
| | odom | Gazebo 실제 | 오차 |
|---|---|---|---|
| 위 표의 튜닝만 | (0.00, 1.00) | (-0.27, 0.96) | **약 28cm, 그대로** |
| + 바퀴 충돌 모양 원기둥 → 공 | (0.004, 0.997) | (0.008, 0.997) | **약 0.4cm** |

- 원인은 미끄럼이 아니라 **회전량 차이**: 90° 명령에 실제로 약 106° 회전(18% 더). 원기둥 바퀴는 바닥 접촉점이 바퀴 안쪽 가장자리로 잡혀 실제 바퀴 간격이 26cm가 아니라 약 22cm처럼 동작했다. 마찰·회전 속도로는 안 바뀜.
- 해결: 바퀴 `<collision>`만 `sphere`(같은 반지름)로 변경. 보이는 모양(`<visual>`)은 원기둥 그대로.
