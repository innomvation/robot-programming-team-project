# 2026-11-01 환경 설정 한 곳 + 실물 모드 (시뮬, AI 작업)

## 한 일
- `table_setting_ws/src/ts_webots_sim/config/environment.yaml`: 실물 치수를 한 파일에 (키 = 측정표 번호 A1…D8, 지금 값 = 10-31 시뮬 값). 값을 바꾸면 `scripts/gen_world.py`가 월드를 다시 만들고 IK·자리 계산·check 스크립트가 같은 값을 쓴다.
- `scripts/robot_io.py`: 주행·odom·팔·그리퍼 명령을 한 곳에서 `ROBOT_MODE=sim|real`로 바꾼다. 실물 안전장치(DRY_RUN, 느린 속도, Ctrl+C 정지, 'yes' 확인, 관절 한계 거부). 실물 실행: `scripts/run_one_chopstick.sh` (먼저 `DRY_RUN=1`).
- `scripts/check_one_chopstick.sh`: 11/5 데모(젓가락 1개 → 자리 1) 시뮬 반복 검사. 지금 값 4/4 PASS (0.2~1.5 cm, 1.1~2.5°). 식탁 +5 cm·수저통 x +3 cm·팔 받침 +1 cm도 PASS. 숫자는 ts_webots_sim/README.md "11-01 결과".

## 실측 때 지킬 것
- 수저통은 로봇 중심에서 옆으로(y) 약 24 cm 안. 더 멀면 집은 뒤 운반 자세에 팔이 안 닿아 시작 전에 거부된다 (y 25.5 cm 시험에서 거부).

## 확인 필요
- 실물 주행·odom 토픽(`/cmd_vel` Twist, `/odom` 추정), 실물 그리퍼 값 = 시뮬 값인지(둘 다 gripper_joint_1 rad, 손가락 폭 미측정)
- 팔 컨테이너(Jazzy, RMW Zenoh, 도메인 30)와 LIMO 베이스(Humble)를 노트북 프로그램 하나에서 같이 쓸 수 있는지 (RMW가 다르면 안 보인다)
- 측정표(PR #20) D2 "시뮬 현재값 0 cm"는 팔 받침 중심 기준. joint1 축은 시뮬에서 −1.1 cm (설정 파일은 joint1 축 기준으로 적음) → 측정표 문구 확인 부탁
