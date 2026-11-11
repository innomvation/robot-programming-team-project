# 모방학습(ACT) — OMX-F 종이컵 집기 (권혁신, 2026-11-08 시작)

리더 팔(OMX-L)로 시범을 보이고, 그 기록으로 ACT(Action Chunking with Transformers, 여러 동작을 한 번에 예측하는 모방학습)를 학습한다.
녹화는 LIMO(팔 컨테이너, Jazzy)에서 rosbag 으로, 변환·학습은 데스크탑(LeRobot, GPU)에서 한다. **실물 팔은 팀장 입회 하에.**

## 1. 녹화 (LIMO)

```bash
# 텔레오퍼레이션 (docs/setup/limo_omx_teleop.md): 리더·팔로워 자세를 맞춘 뒤
docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && ros2 run rmw_zenoh_cpp rmw_zenohd > /tmp/zenohd.log 2>&1'
docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; ros2 launch open_manipulator_bringup omx_ai.launch.py > /tmp/omx_ai.log 2>&1'
# 손목 카메라 -> /wrist_cam/image/compressed (640x480 MJPG 그대로, 30 fps)
docker cp scripts/wrist_cam_pub.py open_manipulator:/tmp/ && docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; python3 /tmp/wrist_cam_pub.py'
# 시범 한 번
docker cp scripts/record_demo.sh open_manipulator:/tmp/
docker exec open_manipulator bash /tmp/record_demo.sh start cup_005   # 시범: 집어 들기 -> 내려놓기 -> 접기, 20~30 s
docker exec open_manipulator bash /tmp/record_demo.sh stop            # 끄는 데 약 15 s 걸린다 (끝 여분은 변환 때 잘림)
```

녹화 토픽: 손목 영상, 리더 명령 `/leader/joint_trajectory`(= 학습할 행동), 리더 각도, 팔로워 실제 각도 `/arm_controller/controller_state`.
`/joint_states` 는 쓰지 않는다 (LIMO 쪽이 팔 관절을 0 으로 내는 메시지가 섞여 있다).

### 시범 배치 (11-11 결정, ADR-9)

- **모든 시범은 한 가지 배치에서 찍는다.** 식기함 하나(**60×40 cm** 검정 우드락 판, LIMO 는 60 cm 변에 평행하게 선다)에 컵·접시·수저꽂이를 시연 배치대로 놓는다.
- **최종 모델용 시범은 최종 식기함(60×40 cm)에서 찍는다.** 40×28 cm 판지는 연습용이다. 판 색과 크기가 달라 손목 화면이 달라지므로, 판지에서 찍은 시범은 연습용으로만 본다.
  물건 자리는 연습 판지와 같게, 각 줄을 LIMO 가 서는 쪽 가장자리에서 같은 거리에 둔다. 그래서 팔에서 물건까지 거리는 같고, 화면에 보이는 반대쪽 줄만 12 cm 더 멀어진다.
- **식기함·식탁 윗면 높이는 LIMO 가 선 바닥에서 16 cm.** 높이가 다르면 손목 화면이 달라져 못 집는다
  (11-11 실물: 11/9 컵 시범과 다른 높이에서 컵 모델이 컵 위에서 망설이다 물러남. 같은 높이였던 접시 모델은 집어 듦).
- LIMO 는 식기함이 항상 **LIMO 의 오른쪽**(팔 몸통을 약 +90° 돌려 집는 쪽)에 오게 세운다.
  몸통 0 이 LIMO 의 어느 쪽인지, +90° 가 오른쪽이 맞는지는 실물에서 확인 필요.
- LIMO 와 식탁·식기함 사이는 **5 cm** (식기함 쪽 바퀴 바깥면 → 가장자리). LIMO 가 서는 자리는 바닥에 노란 마스킹 테이프로 표시한다.
  테이프가 손목 화면에 보이면 모델이 함께 배우므로, 시범 때부터 시연과 같은 자리에 붙인다(모양·위치는 확인 필요).
- 시범은 **이동 자세에서 끝낸다**: 접은 자세(그리퍼 최대 벌림) → 쥐기 → 들기 → 물건 든 채 이동 자세 → 1~2 s 멈춤.
  이동 자세(팔로워 실제 값): 몸통 0.0 / 어깨 −1.6 / 팔꿈치 1.67, 컵 손목 −0.45·회전 0, 접시 손목 −0.19·회전 1.57.
- **LIMO 가 서는 자리는 2곳**(식기함 긴 변 양쪽): 컵·접시 자리와 수저 자리. 두 자리 모두 5 cm·노란 테이프 표시이고,
  식기함이 두 자리 모두 LIMO 오른쪽에 오도록 서로 반대 방향을 보고 선다(수저 자리의 방향은 실물 확인 필요).
- **수저통은 판에 테이프로 붙인다.** 종이컵이 가벼워 수저를 뽑을 때 딸려 오거나 넘어진다.
- 젓가락은 포장을 벗겨 꽂는다. 학습이 잘 안 되면 포장째 낱개로 꽂는 것도 시험한다(11-11).
- **시범 때 LIMO 는 손이나 리모컨으로 테이프 자리에 세운다**(자율주행 아님). 매번 일부러 2~3 cm, 몇 도씩 어긋나게 세운다.
  바꾸는 정도: LIMO↔식기함 ±2~3 cm(가장 중요), 접시·컵 ±1~2 cm, 수저통은 고정, 숟가락·젓가락은 꽂는 대로.
- 수저는 방향 고정 장치 없이 찍되 기울이는 방향만 맞춘다: 숟가락은 LIMO 쪽으로 기대고 2개를 통 양 끝에 벌려 꽂는다.
  젓가락은 2쌍만 벌려 꽂는다. 20개 찍어 실물로 시험한 뒤 판단한다.
- **한 사이클 = 접시 → 컵 → 숟가락 → 젓가락**, 물건마다 따로 녹화해 파일 4개(예: `plate_000`, `cup_000`, `spoon_000`, `chopsticks_000`).
  집은 물건은 손으로 치우고 다음 물건을 찍는다. **이 사이클을 50번** 한다(11-11 공지).
- 이동 자세의 뜻: 물건을 든 채 이동할 때 물건이 LIMO 밖으로 나가지 않고 팔에 무리가 가지 않게 든 자세. 여기까지 온 뒤 녹화를 끝낸다.
- 같은 물건이 여러 개면 집는 순서를 고정한다(수저: 남은 것 중 맨 왼쪽부터, 집은 것은 다시 꽂지 않고 연달아 찍는다).
- 이전 높이에서 찍은 시범(컵 11/9, 접시 11/10)은 최종 모델에 쓰지 않는다.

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

팀원이 LeRobot 녹화 도구로 찍은 데이터(v2.1)는 쓸 시범만 골라 변환하고, 학습에 안 쓴 시범으로 오차를 잰다.

```bash
~/lerobot-venv/bin/python scripts/lerobot_v21_select.py SRC ~/lerobot_data/omx_cup_train --episodes 3,6,8-14 [--cut pick]
~/lerobot-venv/bin/python scripts/eval_offline.py MODEL ~/lerobot_data/omx_cup_held ~/lerobot_data/omx_cup_train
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
**LIMO 에서 실제로 돌린 적은 아직 없다** (Tailscale 로 데스크탑 5555 포트 연결 확인 필요).

## 4. 기록

| 날짜 | 시범 | 잡기 성공 | 비고 |
|---|---|---|---|
| 11-08 | cup_000~004 (5개, 데스크탑에는 000~003) | 4/5 (그리퍼 0.39~0.42 에서 멈춤) | cup_000 은 79 s 로 김. LIMO 배터리 9.4 V 에서 꺼짐 |

| 11-09 (유하민) | 컵 28개 (LeRobot 녹화) | 21개 사용 | 받침이 팔 받침 높이쯤(추정). 최종 모델에 쓰지 않음 |
| 11-10 (김정후) | 접시 44개 | 40개 사용 (실패 4개 제외) | 받침이 LIMO 몸체 높이. 최종 모델에 쓰지 않음 |

- 11-11 학습·실물 결과: `docs/status/2026-11-11.md`. 안 쓴 시범 오차 컵 0.066 / 접시 0.055 rad. 실물은 접시 1회 집어 듦, 컵 실패(시범과 높이가 다름).
- 시험 학습 (11-08, 시범 4개 = 4,701 프레임, ACT 기본값, batch 8, 2,000 스텝, RTX 5060 Ti 3.5 분, GPU 메모리 2.1 GB): 손실 7.03 -> 1.18, 행동 L1 오차 0.47 -> 0.21. 변환·학습 경로가 동작함을 확인한 것뿐이고, 4개로는 실물 성능을 기대하지 않는다.

- 처음 보는 시범으로 잼 (11-09, 위 모델, cup_004 는 학습에 안 넣음). 평균 오차는 학습에 쓴 cup_002 0.155 rad, 처음 보는 cup_004 0.167 rad 로 비슷하다.
  학습에 쓴 시범도 제대로 못 외운 상태(시범·학습 모두 부족)라서 비슷한 것이다. 처음 보는 시범에서 몸통 0.08→0.17, 손목 회전 0.06→0.17, 그리퍼 0.07→0.13 rad 로 커졌다(컵 위치에 따라 달라지는 관절).

다음: 시범을 20~50개로 늘리고(11-09 부터 `d1109_*`, 컵 위치를 2~3 cm 씩 바꿈, LIMO 옆 20~25 cm), 2만 스텝 이상 학습한 뒤 학습에 안 넣은 시범·위치로 다시 잰다.
실물 실행기는 작성했지만 LIMO 실물 실행은 아직 검증하지 않았다.
