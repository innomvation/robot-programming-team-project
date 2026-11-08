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

## 2. 변환·학습 (데스크탑)

```bash
python3 -m venv --without-pip ~/lerobot-venv   # pip 은 다른 venv 의 pip --python 으로 넣음
~/lerobot-venv/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128   # RTX 50xx
~/lerobot-venv/bin/python -m pip install "lerobot[dataset,training]" rosbags          # lerobot 0.7.0 (11-08)
# 시범 폴더들(~/demos_raw/cup_*) -> LeRobot 데이터셋
~/lerobot-venv/bin/python scripts/bags_to_lerobot.py ~/demos_raw ~/lerobot_data/omx_cup
~/lerobot-venv/bin/lerobot-train --dataset.repo_id=local/omx_cup --dataset.root=$HOME/lerobot_data/omx_cup \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false --trackio.enable=false \
  --steps=2000 --batch_size=8 --output_dir=$HOME/lerobot_runs/act_test
```

데이터셋: 프레임 = 손목 영상 30 fps, `observation.state` = 팔로워 [joint1..5, gripper], `action` = 리더 명령 [joint1..5, gripper].
움직이지 않는 앞뒤는 잘린다(1 s 여유).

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
데스크탑 단독 시험(가짜 클라이언트로 녹화 프레임 전송)은 됨. **LIMO 에서 실제로 돌린 적은 아직 없다** (Tailscale 로 데스크탑 5555 포트 연결 확인 필요).

## 4. 기록

| 날짜 | 시범 | 잡기 성공 | 비고 |
|---|---|---|---|
| 11-08 | cup_000~004 (5개, 데스크탑에는 000~003) | 4/5 (그리퍼 0.39~0.42 에서 멈춤) | cup_000 은 79 s 로 김. LIMO 배터리 9.4 V 에서 꺼짐 |

- 시험 학습 (11-08, 시범 4개 = 4,701 프레임, ACT 기본값, batch 8, 2,000 스텝, RTX 5060 Ti 3.5 분, GPU 메모리 2.1 GB): 손실 7.03 -> 1.18, 행동 L1 오차 0.47 -> 0.21. 변환·학습 경로가 동작함을 확인한 것뿐이고, 4개로는 실물 성능을 기대하지 않는다.

다음: 충전 후 20~50개로 늘리고(컵 위치를 2~3 cm 씩 바꿈, LIMO 옆 20~25 cm), 학습에 안 넣은 위치 10곳에서 성공률을 잰다.
학습한 정책을 실물에서 돌리는 실행기는 아직 없다.
