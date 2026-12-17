# 실물 LIMO·OMX-F 시험 도구와 기록 (2026-11-07)

결과와 배운 점은 `docs/status/2026-11-07-real-limo-first-test.md`. **실물 팔·바퀴는 팀장 입회 하에, DRY_RUN 부터.**

## 스크립트 (`scripts/`)

```bash
# 팔: 팔 컨테이너 안에서 (Jazzy). 막히면 멈추고 빠진다
docker cp scripts/safe_arm.py open_manipulator:/tmp/
docker exec open_manipulator bash -lc "source /opt/ros/jazzy/setup.bash; DRY_RUN=1 python3 /tmp/safe_arm.py 'A [0, -1.65, 1.6, 1.4, 0] | G 0.60'"

# 바퀴: LIMO 호스트 (Humble). control_mode 가 1 이어야 움직인다 (리모컨 켜고 스틱 놓기)
python3 scripts/move_rel.py "F 0.10 | T 30"          # 차폭 감지: MARGIN=0.05 LOOK=0.10

# 지도: /scan 의 각도 범위를 고쳐 slam_toolbox 가 버리지 않게
python3 scripts/scan_fix.py &
ros2 run slam_toolbox async_slam_toolbox_node --ros-args -p base_frame:=base_link -p scan_topic:=/scan_fixed -p resolution:=0.03

# 지도 정리: SLAM 지도 -> 직선 벽 방 + 테이블·컵 장애물
python3 scripts/room_shape.py data/maps/room_v2.yaml /tmp/room data/cups.json -0.5 -0.05
```

데스크탑에서 실물 토픽 보기: LIMO 센서를 `ROS_LOCALHOST_ONLY` 없이 켜고 양쪽에
`FASTRTPS_DEFAULT_PROFILES_FILE=scripts/fastdds_tailscale_{limo,desktop}.xml` (Tailscale 주소 고정 — 바뀌면 다시 만든다).

## 데이터 (`data/`)

- `maps/room_v2*`: 리모컨으로 그린 방 지도(원본), 방 모양 정리본, 주행용(테이블·컵 장애물). 0.03 m/칸, 같은 SLAM 좌표.
- `cups.json`: 앞 깊이 카메라로 잰 컵 6개 위치(지도 좌표, 바닥 −0.10).
- `wrist_calib/`: 손목 카메라 보정 사진 12장(`c*.jpg`)과 그때 관절각(`q*.txt`), 컵 윗면 타원(`disc.json`), 손으로 맞춘 잡기 자세(`guided.txt`)와 그 순간 사진(`guided.jpg`).
