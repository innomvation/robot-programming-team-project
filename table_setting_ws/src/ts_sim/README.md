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
