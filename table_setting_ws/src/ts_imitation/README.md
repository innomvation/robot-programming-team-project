# 모방학습(ACT) — OMX-F 컵·접시 집기 (2026-11-08 시작, 11-11 녹화 기준 반영)

리더 팔(OMX-L)로 시범을 보이고, 그 기록으로 ACT(Action Chunking with Transformers, 여러 동작을 한 번에 예측하는 모방학습)를 학습한다.
녹화는 LIMO(팔 컨테이너, Jazzy)에서 rosbag 으로, 변환·학습은 데스크탑(LeRobot, GPU)에서 한다. **실물 팔은 팀장 입회 하에.**

Notion 「OMX 사용법」의 **Cyclo Intelligence UI 방식**을 사용할 때는 [LIMO 연결·녹화·ACT 학습 준비 절차](../../../docs/setup/omx_cyclo_limo.md)를 따른다. 아래 명령은 팀에서 먼저 시험한 **기존 MCAP 방식**이다. 두 녹화 방식을 같은 시범에서 동시에 실행하지 않는다.

> **11/16 최신 기준:** 컵·접시·숟가락·젓가락 모두 리더 그리퍼를 끝까지 닫는다. 시범은 물건을 든 채 **11/13 시범의 끝 자세 중간값**에서 1~2초 멈춘 뒤 끝낸다. PR #45 `arm_provisional.yaml`의 공통 이동 자세(j1~j5)는 명령 `[0.001, -1.572, 0.686, 1.348, 0.180]` rad, 실제 도달값 중간값 `[0.001, -1.582, 0.699, 1.450, 0.190]` rad이다. 11/11에 기록한 팔꿈치 1.67 rad 등의 자세값은 더 이상 사용하지 않는다. 집기 정책은 쥐고 드는 데까지 실행하고, 이후 통일된 이동 자세로 가는 것은 집기 서버의 정해진 동작이 맡는다(PR #40 ADR-9 13·14번, PR #45). **새 자세의 실물 물체 유지·간섭은 미검증이다.** 11/8 시험 시범처럼 다시 내려놓거나 빈손으로 접지 않는다.

### 새 시범의 배치와 인계 기준 (11/11·11/16 팀 공지, 오후 정정 반영)

- 최종 식기함은 **검정색 60 × 40 cm**, 윗면 높이는 바닥에서 **16 cm**다. LIMO는 60 cm 변에 평행하게, 바퀴와 식기함 사이 **5 cm**의 테이프 자리에서 대략 세운 뒤 **벽의 80 mm ArUco 마커를 본체 카메라로 읽어** 최종 위치를 맞춘다. ID 0은 접시 자리, ID 2는 컵·수저 자리다. 두 번째 접시는 같은 ID 0에서 벽까지의 목표 거리를 달리한다(실제 거리 미측정). **50 mm 식기함 윗면·손목 카메라 마커 안내는 11/16 오후 정정으로 취소됐다.** 물건은 팔 기준 같은 쪽에 둔다. 마커를 붙인 위치·식기함·테이프·손목 카메라 각도를 먼저 확정하고 배치 사진 1장을 찍는다.
- 팀 PDF의 `DICT_4X4_50` 80 mm 마커를 100% 배율로 인쇄하고 검은 네모 한 변이 80 mm인지 잰다. 흰 테두리를 남긴 채 벽의 본체 카메라 렌즈 높이에 평평하게 고정해 화면 가운데에 전체가 보이게 한다. **마커를 붙인 뒤에는 옮기지 않고 모든 시범과 시연에서 유지한다.** 실물 부착·인식·사진은 아직 확인하지 않았다.
- 컵과 접시는 각각 다른 녹화 이름으로 저장한다. `접은 시작 자세(그리퍼 최대 개방) → 접근 → 리더 그리퍼 끝까지 닫기 → 들기 → 11/13 끝 자세 중간값 → 1~2초 정지 → 종료` 순서다. 컵도 살짝 쥐지 않는다. 다시 내려놓거나 빈손으로 접지 않는다.
- **실제 관절 피드백, 물체 유지, 케이블·테이블 간섭을 확인하면서** 움직인다. 위 명령값은 11/13 시범 중간값이며 실물 이동 검증을 마친 안전값은 아니다. 11/11 이전 수치를 사용하지 않는다. 모터 경고·빨간 불이 나면 시범을 중단하고 원인을 기록한다.
- 벽 마커로 LIMO를 **매번 같은 서는 자리와 목표 거리**에 맞춘다. 일부러 ±2~3 cm 어긋나게 세워 찍던 이전 지침은 11/16 결정 이후 시범에 적용하지 않는다. 컵·접시 위치는 정해진 자리 안에서 **±1~2 cm**만 바꾼다. 두 번째 접시의 다른 벽 거리도 측정해 별도로 기록한다. 먼저 물건별 성공 시범 **20개**로 중간 점검하고, 목표는 각각 **50개**다. 실패하거나 중간에 끊긴 녹화는 번호와 이유를 메모하고 원본은 보존한다.
- 기존 11/9 컵·11/10 접시 녹화는 최종 배치와 다르므로 **최종 모델 학습 목록에 넣지 않는다**. 영상만 보내지 말고 `/root/demos/녹화이름/` 원본 폴더 전체와 시범별 메모(번호·물건 위치·성공/실패·특이사항), 그날 배치 사진을 넘긴다.

### LIMO에 이 저장소 코드 준비

LIMO 호스트는 Humble이지만 OMX 팔은 `open_manipulator` **Jazzy 컨테이너**에서 움직인다. LIMO에 팀 저장소가 없으면 먼저 `git clone --branch dev https://github.com/innomvation/robot-programming-team-project.git ~/robot-programming-team-project`로 받는다. 기존 팀 저장소를 받았으면 `dev`를 최신으로 갱신한다. 로봇 안의 `wego_ws`는 수정하지 않는다.

```bash
cd ~/robot-programming-team-project
git status --short --branch  # 미커밋 변경이 있으면 덮어쓰지 말고 먼저 팀과 확인
git switch dev
git pull --ff-only origin dev
cd table_setting_ws/src/ts_imitation
docker ps --filter name=open_manipulator
docker cp scripts/wrist_cam_pub.py open_manipulator:/tmp/
docker cp scripts/record_demo.sh open_manipulator:/tmp/
```

처음 설정하는 LIMO라면 [리더·팔로워 연결과 모터 점검](../../../docs/setup/limo_omx_teleop.md)을 먼저 따른다. 이미 텔레오퍼레이션과 카메라가 실행 중이면 같은 프로세스를 다시 켜지 않는다.

## 1. 녹화 (LIMO)

```bash
# 텔레오퍼레이션 (docs/setup/limo_omx_teleop.md): 리더·팔로워 자세를 맞춘 뒤
docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && ros2 run rmw_zenoh_cpp rmw_zenohd > /tmp/zenohd.log 2>&1'
docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; ros2 launch open_manipulator_bringup omx_ai.launch.py > /tmp/omx_ai.log 2>&1'
# 손목 카메라 -> /wrist_cam/image/compressed (640x480 MJPG 그대로, 30 fps)
docker cp scripts/wrist_cam_pub.py open_manipulator:/tmp/ && docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; python3 /tmp/wrist_cam_pub.py'
# 시범 한 번 (최종 배치에서 새로 찍는 컵 예시)
docker cp scripts/record_demo.sh open_manipulator:/tmp/
docker exec open_manipulator bash /tmp/record_demo.sh start cup_final_001   # 집어 들기 -> 11/13 끝 자세 중간값에서 정지 -> 종료
docker exec open_manipulator bash /tmp/record_demo.sh stop            # 끄는 데 약 15 s 걸린다 (끝 여분은 변환 때 잘림)
```

`start` 후 실제 녹화 시작 메시지가 출력되는지 확인하고 팔을 움직인다. `stop` 출력의 네 토픽 메시지 수가 **모두 0보다 커야** 한다. 시작·종료 메시지가 없거나 토픽이 빠지면 해당 시범은 학습에 쓰지 않는다. 접시는 `plate_final_001`처럼 별도 이름으로 녹화한다. 데이터 폴더 이름은 다시 쓰지 않는다.

녹화 직후 LIMO 호스트로 **폴더 전체**를 복사해 확인한다. 이 폴더를 데스크탑의 `~/demos_raw/`로 옮겨 아래 변환 명령에 입력한다.

```bash
mkdir -p ~/demos_raw
docker cp open_manipulator:/root/demos/cup_final_001 ~/demos_raw/
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 bag info /root/demos/cup_final_001'
```

녹화 토픽: 손목 영상, 리더 명령 `/leader/joint_trajectory`(= 학습할 행동), 리더 각도, 팔로워 실제 각도 `/arm_controller/controller_state`.
`/joint_states` 는 쓰지 않는다 (LIMO 쪽이 팔 관절을 0 으로 내는 메시지가 섞여 있다).

### 시범 찍는 사람이 넘겨줄 것

다른 팀원이 시범을 찍을 때는 **녹화 폴더**와 **시범마다 한 줄 메모**를 함께 넘긴다. 녹화 파일에는 성공 여부와 조건이 남지 않기 때문이다.

**1) 녹화 폴더** — 컨테이너 `/root/demos/이름` 폴더 통째. 안에 아래 4개 토픽이 있어야 쓸 수 있다.

| 토픽 | 내용 | 학습에서 |
|---|---|---|
| `/wrist_cam/image/compressed` | 손목 카메라 영상 | 입력 |
| `/arm_controller/controller_state` | 팔로워 실제 각도 | 입력 |
| `/leader/joint_trajectory` | 리더 명령 | 정답(따라 할 동작) |
| `/leader/joint_states` | 리더 각도 | 확인용 |

녹화 전 확인: 손목 카메라가 켜져 있는지(`wrist_cam_pub.py`), 팔로워가 리더를 따라오는지, `start` 뒤 녹화 시작 메시지가 나왔는지.
하나라도 빠진 시범은 변환기가 `BAD` 로 알려 준다.

**2) 시범마다 메모** (노션이나 카톡에 표로)

| 이름 | 컵 위치 | 잡기 | 특이사항 |
|---|---|---|---|
| d1109_000 | LIMO 옆 22 cm, 앞쪽 +2 cm | 성공 | |
| d1109_001 | 22 cm, 0 | 실패 | 컵 밀림 |

- 잡기 성공/실패: 실패한 시범은 학습에서 빼거나 따로 둔다(실패 동작을 배우지 않게).
- 컵 위치: 대충이라도 적는다. 나중에 학습에 안 넣은 위치로 시험할 때 고른다.
- 특이사항: 중간에 멈춤, 컵 넘어짐, 배터리 경고, 사람이 화면에 들어옴 등.

**3) 녹화한 날마다 환경** (가능하면 사진 1장)
받침(식탁) 높이·위치와 LIMO 위치, 조명(낮/밤, 형광등), 컵 종류, **손목 카메라 각도를 건드렸는지**(가장 중요).
환경이 바뀌면 모델이 헷갈리므로, 바뀐 날은 시범을 여러 개 모아 찍는다.

## 2. 변환·학습 (데스크탑)

```bash
python3 -m venv --without-pip ~/lerobot-venv   # pip 은 다른 venv 의 pip --python 으로 넣음
~/lerobot-venv/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128   # RTX 50xx
~/lerobot-venv/bin/python -m pip install "lerobot[dataset,training]" rosbags          # lerobot 0.7.0 (11-08)
# 시범 폴더들(~/demos_raw/cup_*) -> LeRobot 데이터셋. 이미 있으면 멈춘다 (새로 만들려면 --overwrite)
~/lerobot-venv/bin/python scripts/bags_to_lerobot.py ~/demos_raw ~/lerobot_data/omx_cup [--overwrite] [--skip-bad]
~/lerobot-venv/bin/lerobot-train --dataset.repo_id=local/omx_cup --dataset.root=$HOME/lerobot_data/omx_cup \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false --trackio.enable=false \
  --steps=2000 --batch_size=8 --output_dir=$HOME/lerobot_runs/act_test
```

데이터셋: 프레임 = 손목 영상 30 fps, `observation.state` = 팔로워 [joint1..5, gripper], `action` = 리더 명령 [joint1..5, gripper].
움직이지 않는 앞뒤는 잘린다(1 s 여유).
변환 전에 시범을 전부 검사한다(손목 영상·팔 각도·리더 명령이 있는지, 팔이 움직였는지). 못 쓰는 시범이 하나라도 있으면
기존 데이터셋을 건드리지 않고 멈추고, `--skip-bad` 를 주면 그 시범만 빼고 변환한다.

## 3. 실물 실행 (학습한 정책)

정책은 데스크탑 GPU에서 돌고(추론 약 6 ms, 첫 회 약 270 ms), LIMO 는 영상·각도를 보내고 행동 묶음(100 스텝 = 3.3 s)을 30 Hz 로 팔로워에 보낸다.

```bash
# 데스크탑
~/lerobot-venv/bin/python scripts/act_server.py ~/lerobot_runs/act_test/checkpoints/002000/pretrained_model --port 5555
# LIMO 팔 컨테이너: 리더 텔레오퍼레이션 끄고 follower 만 (omx_f_follower_ai), wrist_cam_pub.py 켠 상태
docker cp scripts/act_client.py open_manipulator:/tmp/
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; DRY_RUN=1 python3 /tmp/act_client.py 100.96.240.111 --duration 10'   # 먼저 DRY_RUN
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; python3 /tmp/act_client.py 100.96.240.111 --duration 40'
```

안전장치(`act_client.py`): 팔로워 관절 한계로 자름(리더 명령에 어깨 −2.17 처럼 한계 밖 값이 있었다), 스텝당 0.05 rad,
막힘(실제−명령 0.25 rad, 손목 0.40 rad 가 0.5 s) 시 정지, 서버 답 1 s 없으면 정지, 시간 제한, 리더가 켜져 있으면 시작 거부.
실행 중에도 손목 영상이 0.3 s, 팔 각도가 0.2 s 넘게 안 오거나 리더 토픽이 들어오면 새 명령을 멈추고 끝낸다.
끝낼 때 팔 각도가 오래된 것이면 그 값으로 되돌리지 않고 마지막 명령에서 멈춘다.
데스크탑 단독 시험(가짜 토픽, DRY_RUN)에서 영상 끊김·각도 끊김·리더 켜짐·정상 끝을 확인했다(11-09).
**11/11 LIMO 실물에서 처음 돌렸다:** 접시 모델은 접시를 1회 집어 들었고, 컵 모델은 컵 위에서 망설이다 못 집었다 (기록: PR #49의 `docs/status/2026-11-11.md`, 원인 분석: PR #40의 ADR-9 배경).

## 4. 기록

| 날짜 | 시범 | 잡기 성공 | 비고 |
|---|---|---|---|
| 11-08 | cup_000~004 (5개, 데스크탑에는 000~003) | 4/5 (그리퍼 0.39~0.42 에서 멈춤) | cup_000 은 79 s 로 김. LIMO 배터리 9.4 V 에서 꺼짐 |

- 시험 학습 (11-08, 시범 4개 = 4,701 프레임, ACT 기본값, batch 8, 2,000 스텝, RTX 5060 Ti 3.5 분, GPU 메모리 2.1 GB): 손실 7.03 -> 1.18, 행동 L1 오차 0.47 -> 0.21. 변환·학습 경로가 동작함을 확인한 것뿐이고, 4개로는 실물 성능을 기대하지 않는다.

- 처음 보는 시범으로 잼 (11-09, 위 모델, cup_004 는 학습에 안 넣음). 평균 오차는 학습에 쓴 cup_002 0.155 rad, 처음 보는 cup_004 0.167 rad 로 비슷하다.
  학습에 쓴 시범도 제대로 못 외운 상태(시범·학습 모두 부족)라서 비슷한 것이다. 처음 보는 시범에서 몸통 0.08→0.17, 손목 회전 0.06→0.17, 그리퍼 0.07→0.13 rad 로 커졌다(컵 위치에 따라 달라지는 관절).

11/9 당시 다음 계획: 시범을 20~50개로 늘리고(`d1109_*`, 컵 위치를 2~3 cm 씩 바꿈, LIMO 옆 20~25 cm), 2만 스텝 이상 학습한 뒤 학습에 안 넣은 시범·위치로 다시 잰다. **11/11 이후 최종 시범 배치는 이 문서 첫 부분의 새 기준을 따른다.**
실물 실행기는 작성했지만 LIMO 실물 실행은 아직 검증하지 않았다.
