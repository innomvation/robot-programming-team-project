# 시연장 지도·출발 자리·벽 지도 위치 찾기 작업 지침서 (2026-12-04)

12/04 시연장(room_1204)에서 한 작업과, 팀원이 같은 일을 다시 할 때 따라 하는 순서를 적는다.

## 1. 한 줄 요약
- 시연장 방을 SLAM으로 스캔해 지도 `room_1204`를 만들었다.
- LIMO **최종 출발 자리**를 정했다. 위치 추정은 켜질 때 LIMO가 여기 있다고 본다.
- 식기함·식탁 자리를 새 출발 자리 기준으로 다시 저장했다 (실측 크기).
- 위치 추정이 "위치 잃음"이면 **벽 지도로 위치를 다시 찾아 넣어 주는 노드** `ts_wall_reloc.py`를 더했다. 기존 위치 추정(`ts_localizer`)은 그대로 둔다.

## 2. 파일 위치
| 파일 | 저장소 | LIMO |
|---|---|---|
| 벽 지도 위치 찾기 노드 | `table_setting_ws/src/ts_demo/nav2/ts_wall_reloc.py` | `~/ts_demo/nav2/ts_wall_reloc.py` |
| 지도·표 | `table_setting_ws/src/ts_demo/nav2/maps/` | `~/ts_demo/nav2/maps/` |
| 표·지도 만드는 도구 (노트북용) | `tools/wall_map/` | - |
| 가구 자리 | - | `~/.config/ts_demo/map.yaml` (예전 것: `map.yaml.bak_1204`) |
| 출발 자리 | - | `~/.config/ts_demo/poses.yaml` 의 `home` (안 바꿈) |

`maps/` 안:
- `room_1204.pgm/.yaml`: SLAM 원본 지도 (가구 포함, 3 cm 칸)
- `room_1204_clean.pgm/.yaml`: 정돈한 지도 (벽 한 줄 + 장애물 C·D, 가구 뺌). RViz·시뮬용
- `room_1204_walls.json`: 벽 꼭짓점 13개 + 장애물 (Webots 월드 만들 때 씀)
- `home_1204.json`: 출발 자리가 지도에서 어디인지 + 가구의 출발 자리 기준 값
- `wall_lookup_1204.npz`: 벽 지도 위치 찾기용 표 (칸마다 가장 가까운 벽 점)

## 3. 정한 값
지도 좌표 = SLAM 시작 자리 기준 (m, 도).

| 항목 | 지도 좌표 | 출발 자리 기준 | 크기 |
|---|---|---|---|
| 출발 자리 | (0.494, -0.959, -1.5°) | (0, 0, 0) | - |
| 식기함 | (2.197, -0.017) | 앞 1.678, 왼쪽 0.986, 7.8° | 60×40 cm (실측) |
| 식탁 1 | (5.595, -0.433) | 앞 5.086, 왼쪽 0.659, 7.2° | 65×61 cm (실측) |
| 장애물 C | (4.35, -0.95) | - | 지름 30 cm |
| 장애물 D | (2.72, -1.18) | - | 지름 30 cm |

- 출발 자리는 바퀴 기록(odom)이 아니라 **라이다 스캔을 지도에 맞춰** 구했다 (점 100%가 5 cm 안). 지도 만드는 동안 바퀴 기록이 1 m쯤 틀어졌기 때문이다.
- 지도에서 가구가 0.84×0.60처럼 크게 보이는 것은 라이다가 다리·모서리를 잡아서다. 찾기에는 실측 크기를 쓴다.

## 4. 시연 날 순서 (매번)
1. LIMO를 **출발 자리에, 같은 방향으로** 놓는다. (바닥에 테이프로 표시해 두기)
2. LIMO를 켠다. 컨테이너가 다 뜨면 위치 추정·Nav2·BT를 켠다:
   ```bash
   cd ~/limo_jazzy/docker
   bash limo_jazzy.sh loc-up
   bash limo_jazzy.sh nav2-up
   bash limo_jazzy.sh bt-up
   ```
3. 벽 지도 위치 찾기를 켠다 (아직 `loc-up`에 안 묶음, 손으로 켬):
   ```bash
   docker exec -d ts_apps bash -c "source /opt/ros/jazzy/setup.bash; cd /home/wego/ts_demo/nav2; exec python3 -u ts_wall_reloc.py > /tmp/ts_wall_reloc.log 2>&1"
   ```
4. 위치가 맞는지 본다. 아래 로그가 나오면 정상:
   ```bash
   docker exec ts_apps tail -5 /tmp/ts_localizer.log     # "가구 1 개로 위치 고침: 0.03 m" 같은 줄
   docker exec ts_apps tail -5 /tmp/ts_wall_reloc.log    # 잃었을 때만 "벽 지도 위치: {... ok: true, sent: true}"
   ```
5. 태블릿 앱에서 위치가 지도 위에 맞게 나오면 주문한다.

## 5. 위치가 이상할 때
| 증상 | 할 일 |
|---|---|
| 로그에 `위치 잃음 … match_far` 가 계속 | LIMO가 출발 자리가 아닌 데서 켜졌다. 벽 지도 노드가 켜져 있으면 몇 초 안에 고친다. 안 고쳐지면 출발 자리에 놓고 아래 "다시 시작" |
| 다시 켰는데 예전 틀린 위치가 이어짐 | 위치 추정은 10분 안에 저장된 위치가 있으면 그걸 이어 쓴다. 상태 파일을 치우고 다시 켠다 (아래) |
| 벽 지도 로그에 `ambiguous` / `weak` | 스캔이 지도와 잘 안 맞는다 (사람이 많이 서 있음, 가구 옮김). 사람을 비키게 하거나 출발 자리로 옮긴다 |

다시 시작 (LIMO를 출발 자리에 놓은 뒤):
```bash
cd ~/limo_jazzy/docker
bash limo_jazzy.sh loc-down
docker exec ts_apps mv /home/wego/.config/ts_demo/localizer_state.yaml /home/wego/.config/ts_demo/localizer_state.yaml.old
bash limo_jazzy.sh loc-up
```

## 6. 벽 지도 위치 찾기는 어떻게 도나 (`ts_wall_reloc.py`)
- `/ts/localizer/state` 의 `lost` 가 참일 때만 일한다. 2초마다 확인, 한 번 넘기면 10초 쉰다.
- 지금 라이다 스캔 1장을 표(`wall_lookup_1204.npz`)에 맞춘다 (ICP).
  1. 먼저 지금 추정 자세 근처 7곳에서 시작 (약 0.5초)
  2. 안 맞으면 방 전체 후보 272곳 × 8방향 (Jetson에서 약 12초)
- 넘기는 조건: 점 70% 이상이 벽 5 cm 안, 가운데 오차 4 cm 아래, (전체 찾기면) 2등과 점수 차 0.15 이상.
- 맞으면 `/initialpose` (RViz 2D Pose Estimate와 같음) 로 넘긴다. 바퀴는 안 움직인다.
- 상태는 `/ts/wall_reloc/state` (JSON) 로 낸다.
- 계산만 해 보기: `python3 ts_wall_reloc.py --dry --cooldown 0`
- LIMO 컨테이너엔 scipy가 없어서, 무거운 계산(거리 표)은 노트북에서 미리 해 둔다. LIMO 쪽은 numpy만 쓴다.

12/04 시험 결과:
- 노트북에서 저장 스캔 3장: 출발 자리와 1~3 cm 안, 2등과 점수 차 0.99
- LIMO 실물: 위치 잃음 상태에서 0.47초 만에 찾아 넘김 (fit 0.996) → 바로 "가구로 위치 고침" 이어짐

## 7. 방이나 배치가 바뀌면 (다시 만드는 법)
노트북 (Ubuntu + ROS 2, python3-scipy·opencv·pillow 필요). 도구는 지금 폴더의 파일을 읽으므로 `maps/` 에서 실행한다.

1. **SLAM으로 새 지도**: LIMO에서 slam_toolbox 를 켜고 (Jazzy는 lifecycle: `ros2 lifecycle set /slam_toolbox configure` → `activate`), 천천히 몰고 다닌 뒤 `ros2 run nav2_map_server map_saver_cli -f room_XXXX`.
2. 지도를 `maps/` 에 넣고, 도구의 파일 이름(`room_1204`)을 바꾼다.
3. **정돈 지도** (선택): `python3 ../../../../../tools/wall_map/clean_map.py` → `_clean` 지도 + `_walls.json`. 장애물·가구 자리는 파일 위쪽 상수에서 고친다.
4. **출발 자리 구하기**: LIMO를 출발 자리에 두고 스캔 10장을 `scan_now.json` 으로 받은 뒤 `python3 ../../../../../tools/wall_map/locate_now.py <대략 x> <y> <yaw>` → 결과를 `home_1204.json` 에 적는다.
5. **가구 자리**: 지도 좌표를 출발 자리 기준으로 바꿔 LIMO `~/.config/ts_demo/map.yaml` 에 적는다 (`frame: home`, `x, y, yaw, w, h`). 바꾸기 전에 꼭 백업.
6. **표 만들기**: `python3 ../../../../../tools/wall_map/build_wall_lookup.py` → `wall_lookup_1204.npz`. 배치가 최종이면 가구도 벽처럼 쓴다 (`KEEP_FURNITURE = True`).
7. `ts_wall_reloc.py` 와 `maps/` 를 LIMO `~/ts_demo/nav2/` 로 복사하고 노드를 다시 켠다.
8. 노트북에서 지도 보기: `bash ../../../../../tools/wall_map/view_map.sh` (도메인 77, LIMO와 안 섞임).

## 7-1. 12/14 부터: 스크립트로 다시 만들기 (5분)
배치가 바뀌면 (가구가 지도와 수십 cm 다르면 위치 추정이 '위치 잃음') 아래 순서. LIMO 는 리모컨으로 사람이 몬다.
1. LIMO: `bash ~/ts_demo/remap.sh start 1217` → BT·Nav2·위치 추정 끔, 스캔 중계 + slam_toolbox 켬
2. 천천히 몰기: 식기함·식탁 둘레 한 바퀴 (붙을 면은 가까이), 가벽 둘레. **끝에 출발 자리·출발 방향에 세운다**
3. LIMO: `bash ~/ts_demo/remap.sh save` → `~/maps/room_1217.*` + 그 순간 LIMO 자세 (= 출발 자리)
4. 노트북: `python3 tools/limo_boot/remap_furniture.py 1217` → 식기함·식탁 자리 뽑기 + 그림 `~/maps/remap_1217/remap_1217.png`.
   이름이 뒤바뀌었으면 `--swap`. 짝짓기는 지금 map.yaml 의 가구 자리에 가까운 쪽 (크기는 라이다가 한두 변만 보면 틀려서 안 씀)
5. 그림이 맞으면 LIMO: `bash ~/ts_demo/remap.sh apply ~/maps/furniture_map_1217.yaml` → map.yaml 백업·교체, 다시 켬. 그만두려면 `remap.sh cancel`
- 라이다 빔 수가 하나 모자라 slam_toolbox 가 스캔을 버린다 ("248 readings, expected 249") → 스크립트가 /scan → /scan_slam 중계를 같이 켠다.

## 8. 남은 일
- [ ] `ts_wall_reloc.py` 를 `limo_jazzy.sh loc-up` 에 묶어 자동으로 켜기 (지금은 손으로 켬)
- [ ] 바닥에 출발 자리 테이프 표시
- [ ] Webots 시연장 월드 (`room_1204_walls.json` + 가구 + 장애물 C·D)
- [ ] 태블릿 주문 → BT 미션 시작 확인 (12/03부터 BT가 idle 로 남는 문제)
- [ ] **팔이 접시를 못 잡음** (12/04 확인) → 잡기 담당 확인 필요
