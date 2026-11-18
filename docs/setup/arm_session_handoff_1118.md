# 실물 팔 세션 인수인계 (2026-11-18 16시경)

리드(권혁신)가 "팔 움직이는 건 다른 세션에서" 하기로 함. 이 세션이 실물 OMX-F 팔 집기 시험을 이어 맡는다. 답은 한국어, 쉬운 말, 결론 먼저.

## 꼭 지킬 것
- **팔은 무조건 ROS MCP 로** (리드 지시). `connect_to_robot ip=100.74.196.60 port=9092` → `/ts/arm/run`, `/ts/arm/traj`, `/ts/arm/stop` 에 publish, 상태는 `/ts/arm/status` subscribe. SSH `arm_cli.py` 는 결과 확인(status)에만.
- 리드가 옆에 있을 때만 움직인다. 리드는 "계속할까요" 묻지 말고 그냥 진행하길 원함. 
- 모든 물건은 **팔을 든 채로** 시작·끝 (기본 자세 = 든 자세 `[0, -0.798, 0.983, 0.939, 0]`, config/arm_daemon.yaml fold_q). 접은 높이에서 옆으로 돌면 그리퍼가 LIMO 윗판에 끌림. 물건을 쥔 채 접지 말 것.
- 12번 모터 과열 이력: 팔을 뻗은 채 오래 두지 않기. 온도는 드라이버 xacro 에 항목이 없어 아직 못 읽음(경보 "unknown").
- LIMO `wego_ws` 수정 금지, apt/dpkg 금지, 프로세스는 PID 로만 종료.
- 커밋: ~/rpt-armd (브랜치 feature/arm-daemon, PR #55) 에 한국어 "종류(범위): 요약"+이유, AI 기여 표시 절대 없음, 작성자 권혁신, push 는 이 브랜치에 해도 됨. merge·force 금지.

## 지금 켜져 있는 것 (LIMO, Tailscale 100.74.196.60, 학교 와이파이 172.17.48.171)
- 센서: `ros2 launch wego teleop_launch.py viz:=true` (호스트, Humble, ROS_LOCALHOST_ONLY=1) + 본체용 rosbridge 9091.
- 팔: open_manipulator 컨테이너에 `rmw_zenohd` + `omx_f_follower_ai.launch.py` (Fast DDS, 도메인 0), 팔 데몬(실제 모드, `arm_daemon.sh status`), physical_ai_server 컨테이너에 팔용 rosbridge 9092 (`/root/rb9092.sh`, 오늘 topics_glob 오류 고침 9853831).
- 팔 전원: 리드가 12V 5A 어댑터로 바꿨을 수 있음(확인 안 됨).

## 명령 형식
- run: `{"id":"x","seq":"A 2.0 [q1..q5] | G 0.55 1.0 | ...","scale":1.0,"tol":[..5개],"timeout_s":30}` (run 은 30 s 상한 → 길면 나눠 보냄, 기본 scale 1.5 = 1.5배 느리게).
- traj(미리 만든 순서): `{"id":"x","preset":"plate_1","dx":0.04,"dz":0.0,"speed_scale":1.0,"put_back":true,"tol":[0.12,0.15,0.12,0.2,0.15],"timeout_s":90}`. preset: plate_1/2, cup_1/2, chopsticks_1/2, spoon_1/2 (config/grasp_seqs). dx = 팔 축에서 바깥(+), dz = 위(+), ±0.05 m. until:"pre"|"lift" 로 중간까지만.
- 결과: `/ts/arm/result` 는 이전 결과가 남아 있을 수 있으니 status 의 last_result.id 로 확인.
- 손목 사진: LIMO `/tmp/burst.py` (1초마다 /tmp/burst_NN.jpg, 시간은 파일 안 t0 조건), 한 장은 `/dev/video2` 를 cv2 로 (scratchpad calib_1118/grab.sh). LIMO 에 ffmpeg 없음.

## 오늘 결과
- 접시 plate_1: 시범 값 그대로면 판 가장자리 위에서 닫힘(빈손) → **dx +0.04 로 테두리를 잡음**. 쥔 뒤 이동에서 joint2 가 0.108 처져 기본 허용 오차(0.06)에 걸림 → tol 넓힘. 든 자세 기본으로 바꾼 뒤 전체 순서(잡기→보여주기→되놓기) **성공: speed_scale 0.4 72.6 s, 1.0 32.1 s**. 그리퍼 값 -0.06~-0.07 (얇아서 잡음 판정은 카메라로 해야 함).
- 카메라 실측 사진(자 30 cm + 접시 14 cm, 오른쪽 판 위, 높이 5단계): /tmp/claude-1000/-home-hyeokshin-kwon/e70d5e1d-2d31-4ed0-889a-b2eeaaf4c76f/scratchpad/calib_1118/R_p1~p5.jpg, 그때 관절값은 같은 폴더 이름 순서 기록 없음 → 다시 찍으면 관절값도 같이 저장할 것.
- 손목 카메라는 그리퍼보다 약 49° 더 아래를 봄(그리퍼를 60° 숙이면 카메라가 리모 몸통을 봄).

## 리드가 원하는 다음 일
1. 팔을 더 빠르게 (지금 traj speed_scale 상한 1.0 = 시범 속도 99 백분위; 더 올리려면 arm_traj 한계를 실물로 단계적으로 시험).
2. 다른 물건: plate_2, cup_1/2, spoon, chopsticks 도 같은 방식(든 자세, dx/dz 맞추기, 손목 사진으로 확인).
3. 쥔 뒤 운반은 높이 든 자세(옆, r 0.17 m, z 0.19 m)로 — 접는 쪽으로 내리지 않기.
4. 잡았는지 확인: 그리퍼 값(컵) + 손목 사진(접시·수저).
