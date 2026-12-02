# LIMO 실물 시험 보조 스크립트 (11/26~28, 김정후)

접근 → (보정) → ACT 모델을 실물 팔로 한 번 시험하고 결과를 한 줄 남기는 스크립트들이다. **`~/limo_run/` 에 복사해서 쓴다** (시험 로그와 `results.jsonl` 이 그 폴더 기준이고, `reset_clean.sh` 가 같은 폴더의 `reset.sh` 를 부른다).
노트북에서 LIMO(`wego@100.74.196.60`, tailscale) 로 SSH 하고, 모델은 노트북 GPU 로 돌린다 (`~/act_infer_venv`). 팔 켜기·잠금 해제는 **사람 허락 뒤에** `arm_up.sh` 의 명령을 직접 실행한다 (스크립트는 켜지 않는다).

| 파일 | 하는 일 |
|---|---|
| `cup_trial.sh LABEL MODEL_DIR [HORIZON DZ REFINE KIND RULE]` | 팔 상태 점검 → act_try 대기 → 스캔 + 접근 요청 → 끝까지 기다림 → `results.jsonl` 에 기록. `KIND` = cup / plate / chopsticks, `RULE` = leftmost / rightmost / only |
| `reset.sh` | 그리퍼 0.60 으로 열고 접힌 자세로 (받침 자세에서도 올라감) |
| `reset_clean.sh` | `reset.sh` + 데몬만 다시 켜서 '쥔 상태' 표시를 지움. **쥔 채 끝난 시험 뒤에 쓴다** (표시가 남으면 다음 스캔 뒤 팔이 뻗은 채 접히지 않는다). BT 잠금 검사를 비운 설정으로 켠다 |
| `series.sh "label:key:hz ..."` | 여러 번 이어서 시험 (매번 원위치) |
| `tally.py` | `results.jsonl` 을 라벨별로 집계 |
| `cup_trial_yaw.sh` | `cup_trial.sh` 와 같고 `YAW=1.58` 을 주면 접근 자세부터 손가락 방향 (q1-q5) 을 맞춘다. 컵 옆에 접시가 붙어 `--refine` 이 한 상자로 잡을 때 보정 없이 쓴다 (12/01) |
| `place_table_left.py` | **접시** 를 쥔 자세에서 시작해 팔 축 기준 `--deg` (기본 90°) · 거리에 IK 로 놓고 접힌 기본 자세로 돌아온다. 호 모양 경로 (`--peak`), 놓은 뒤 사진 저장. 기본은 계산만, `--go` 로 보냄 |
| `place_cup.py RUN_DIR` | **컵**: 컵 모델 출력을 시험 사진으로 다시 계산해 닫은 자세 값 (숙임·손목) 을 쓰고, `--deg/--radius` 로 놓을 자리를 지정 (`--leftmost` 는 각도를 올려 가며 데몬 검사를 통과하는 가장 왼쪽 탐색) |
| `place_stick.py RUN_DIR` | **젓가락**: 위와 같고 손 방향을 유지해 막대 방향을 보존, 놓는 높이 제한 (`--release-up`), 기본 놓는 자리 `FIXED_TARGET` (`--deg/--radius`, `--target`, `--scan-json` 로 바꿈) |
| `place_back.py RUN_DIR` | 처음 시도: 모델 경로를 거꾸로 따라 집은 자리에 도로 놓기 (참고용, 위 방식으로 대체) |
| `place_table_left_settings.json` | 접시 놓기 설정 사본과 이력 |
| `seq_all.sh` | 접시 → 컵 → 젓가락 쥐기·놓기를 이어서 한 번에 (쥠 값 가드, 쥐기가 끝까지 안 가면 그 단계 놓기 생략) |
| `seq_plate_cup_stick.sh` | 12/02 판 순서 실행: 컵은 보정 방식 (보정 최대 2번·`--go-anyway`·보정 뒤 내리기), 젓가락 놓는 자리 58.7°, **스캔·쥐기가 안 되면 다음 단계로 넘어가지 않고 멈춘다** (보고부터) |

**12/01 속도**: 스크립트 기본 속도는 모두 1.4 (`SPEED` 환경 변수·`--speed` 로 바꿈). LIMO 데몬 `traj_speed_scale_max` 도 1.4 로 올려 둔 상태다 (LIMO 컨테이너 설정만, 저장소 `config/arm_daemon.yaml` 은 1.0 그대로 → `deploy_arm_daemon.sh` 로 다시 올리면 1.0 으로 돌아간다). 자세한 설계·결과·사고는 `docs/status/2026-12-01-arm-place-ik-and-speed.md`.
| `arm_up.sh` | 팔 켜기·잠금 해제·워밍업 명령 모음 (직접 실행하지 말고 단계별로) |

환경 변수 (`cup_trial.sh`): `SPEED` (스캔·접근·모델 속도 배율을 모두 그 값으로, 데몬 상한 1.0), `H0` (접근 높이 m, 접시 0.07, 젓가락은 0.10), `ONLY_TARGET_OFF` (기본 1: 접근의 '다른 식기가 화면에 있으면 멈춤' 점검을 끔. 시험용), `REFINE_ONLY=1` (보정까지만, 모델을 올리지 않음), `DRY=1` (아무것도 보내지 않고 계획만).

**12/02 변경**
- `cup_trial.sh`: 스캔은 **한 번만** 하고 못 찾으면 멈춘다 (`SCAN_TRIES` 로 재시도 횟수). 컵은 `--go-anyway` 와 보정 뒤 수직 내리기 (`DOWN_AFTER`, 기본 0.0004 m) 가 기본.
- `act_try.py` (저장소 `ts_webots_sim/scripts`): `--arrive settled|tol` (기본 settled), `--down-after-refine M`. joint4 가 자세에 따라 0.18~0.21 rad 덜 가서 허용치 0.2 를 살짝 넘으면 중단되던 것을, 데몬의 settled 도착 판정으로 넘긴다 (속도와 무관: 12~30 s 느린 궤적도 같은 오차).
- `place_cup.py --held-anyway`: 컵 림만 집어 그리퍼 값이 닫힌 값 (-0.04) 으로 나올 때, 사람이 쥔 것을 눈으로 확인했을 때만 그리퍼 값 검사를 건너뛴다.
- 보정 뒤 내리기는 명령값과 거의 상관없이 실제 약 12 mm 내려간다 (명령 0.3 mm → 12.7 mm, 5 mm → 12~18 mm): 하중 처짐 때문으로 보이며 명령으로는 높이를 조절하기 어렵다.
- **데몬 한도 (요청이 통째로 거부됨):** `hold_s` 는 0~10 s, 관절 속도 `traj_vmax` (joint3 1.5 rad/s 등), `traj_speed_scale_max` (LIMO 설정, 현재 1.4). 12/02 에 닫은 뒤 대기를 줄이려고 `hold_s 20` 을 넣었다가 거부돼 되돌렸다.

```bash
# 접시 (보정 없음, 모델 horizon 420)
SPEED=1.0 H0=0.07 ./cup_trial.sh plate_try ~/Downloads/act_close_plate_full_chunk600_model_1125/models 420 0 0 plate leftmost
# 컵 (보정 + 손목 정렬)
SPEED=1.0 ./cup_trial.sh cup_try ~/Downloads/act_cup_full_chunk600_model_1126/models 420 0 1 cup rightmost
# 젓가락 방향·위치 보정만 (모델 없음, 쥐지 않음)
REFINE_ONLY=1 SPEED=1.0 H0=0.10 ./cup_trial.sh stick_try /nonexistent 420 0 0 chopsticks leftmost
```

모델 폴더(`...model_1125/models` 등)는 저장소에 없다 (크기가 커서 Drive 로 공유). 쥠 판정은 끝 그리퍼 값: 컵 > 0.30 (0.37~0.46), 접시·빈손은 -0.04 ~ -0.05 (눈으로 확인해야 함).
