# 2026-12-14 시뮬을 실물처럼 나쁘게 (시뮬 현실화)

## 결론
- Webots 시뮬은 라이다·위치·바퀴가 실물보다 훨씬 좋아서, 12/12 실물에서 난 도킹 실패(식기함 ②면 대기 자리 막힘, 가구 옆면 점 0 개)가 시뮬에서 안 보였다.
- 실물에서 잰 오차 다섯 가지를 시뮬에 넣자 실물 실패가 시뮬에서 재현됐고, 원인("검은 긴 면이 빠져 한 변 조각만 보고 가구 중심을 32~45 cm 틀리게 계산")을 시뮬에서 찾았다.
- 이 시뮬로 CheckFurniture 를 고친 결과 (같은 조건 10 판씩): 도킹 성공 4/10 → 9/10, 틀린 가구 위치를 받아들인 횟수 9 → 0. (고친 코드는 이 PR 에 없음, LIMO 판과 따로 합침. diff 는 `tools/sim_realism/results_1212/`)

## 넣은 것 (스위치는 모두 기본 켬, 0 이면 끔)
| 스위치 | 기본 | 뜻 | 근거 (실물) |
|---|---|---|---|
| `SIM_SCAN_DEGRADE` | 1 | 라이다를 `/scan_raw` 로 돌리고 `sim_scan_degrade.py` 가 나쁘게 만들어 `/scan` 으로 | |
| `SPIKE_P` | 0.1 | 장마다 이 확률로 빔 1~2 개를 가짜 짧은 거리 (0.15~0.6 m) 로 (튐) | 12/12 도킹 중 옆 간격 한 장만 8.9 → 1.1 cm |
| `SIM_REFL_SCALE` | 1.0 | 검은 면 반사 모델 (demo_runner.yaml furniture refl) 문턱 배율. 0.6 이면 실물과 비슷 | 12/12 식기함 옆면 점 0 개 |
| `GRAZE_DEG`, `GRAZE_P` | 75, 0.8 | 입사각이 이보다 비스듬하면 이 확률로 빔 뺌 | |
| `SIM_MAPNOISE` | 1 | 지도(가구 목록) 쪽 식기함·식탁을 5~20 cm·0~3° 어긋나게 (`SIM_SEED` 로 고정) | 12/12 CheckFurniture 가 10~18 cm 어긋남 |
| `SIM_LOC_DRIFT` | 1 | 위치 추정 밀림 1 cm/m·0.5°/90° (`SIM_DRIFT_M`, `SIM_DRIFT_DEG90`), 가구 1.8 m 안이면 3 초에 걸쳐 고침 | ts_localizer '위치 잃음' |
| `SIM_ODOM_CMD` | 1 | 바퀴 미끄러짐: 몸은 12/11 실측 비율로 덜 가고 odom 은 명령 기준 (미끄러진 만큼 odom 이 틀림) | docs/measure/limo_arc_1211_log.txt (0.15 m/s 직진 0.84) |
| `SIM_INPLACE_RATIO` | 0.92 | 제자리 회전 비율 (실측 없음, 가정) | |
| `SIM_SCAN_DELAY`, `SIM_ODOM_DELAY` | 0.08,0.15 / 0.065 | 라이다·odom 지연 (s) | 12/12 scan-now -0.145 s, odom-now -0.065 s |
| 반사 세기 | 식기함 11, 식탁 42 | 원래 시뮬은 전부 47 이라 식기함을 식탁으로 봄 | |

## 파일
- `tools/sim_realism/`: `sim_scan_degrade.py`, `bring.sh` (시뮬 켜기, 위 스위치), `run_degrade.sh` (한 판), `run_batch.sh` (seed × 배율 여러 판), `analyze_check.py` (CheckFurniture 진단 로그 표), `room_supervisor.py`·`places_room.yaml`·`poses_sim.yaml`·`raise_furniture.py`, `shadow/webots_ros2_limo/limo_sensors.py` (공용 limo_ws 의 센서 노드 복사본: `/scan_raw`, odom 명령 기준)
- `table_setting_ws/src/ts_webots_sim/scripts/`: `sim_truth_localizer.py` (mapnoise·밀림), `sim_robot_io.py`, `sim_cmd_vel_shaper.py`, `limo_track_1211.py` (12/11 실측 표)
- `tools/sim_realism/results_1212/`: 20 판 표 (`ab_table.txt`), CheckFurniture 수정 diff

## 켜는 법
- 지금 스크립트는 작업 폴더 `~/limo_sim_find` 배치 (그 안에 `src/table_setting_ws/src`) 를 가정한다 (`run_*.sh` 의 `D=$HOME/limo_sim_find`). 저장소에서 쓰려면 `~/limo_sim_find` 로 `tools/sim_realism/*` 를 복사하고 `src` 에 저장소 `table_setting_ws` 를 두거나 `D` 를 고친다. **확인 필요: 저장소 폴더에서 바로 도는지는 아직 안 해 봄.**
- 한 판: `REACH=1 OBJ_REL=cup:0:0.13 SIM_REFL_SCALE=0.6 bash run_degrade.sh 이름` (헤드리스, 로그 `results/이름/`)
- 화면에 띄우기: `GUI=1 DISPLAY_SIM=:1 __GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1` (이 PC 는 NVIDIA 드라이버·라이브러리 버전이 안 맞아 하드웨어 그리기가 안 됨)

## 한계
- 검은 면 반사 모델을 실측 문턱 그대로 쓰면 시뮬이 실물보다 나쁘다 (검은 긴 면이 거의 안 보임). 0.6 배가 실물과 비슷.
- 20 판 모두 식기함 ①면에서 집기까지 가서 ②면 도킹은 시뮬로 확인 안 함.
- 남은 시뮬 실패 1 판: 지도가 20 cm 틀리면 대기 자리 (1 m 앞) 에서 옆 18 cm 를 못 맞춤 → 후진 → 시간 초과.
- 이 브랜치는 `sync/limo-1212` (PR #67) 위에서 만들었다. #67 을 먼저 합친다.
