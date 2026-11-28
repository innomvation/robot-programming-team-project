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
| `arm_up.sh` | 팔 켜기·잠금 해제·워밍업 명령 모음 (직접 실행하지 말고 단계별로) |

환경 변수 (`cup_trial.sh`): `SPEED` (스캔·접근·모델 속도 배율을 모두 그 값으로, 데몬 상한 1.0), `H0` (접근 높이 m, 접시 0.07, 젓가락은 0.10), `ONLY_TARGET_OFF` (기본 1: 접근의 '다른 식기가 화면에 있으면 멈춤' 점검을 끔. 시험용), `REFINE_ONLY=1` (보정까지만, 모델을 올리지 않음), `DRY=1` (아무것도 보내지 않고 계획만).

```bash
# 접시 (보정 없음, 모델 horizon 420)
SPEED=1.0 H0=0.07 ./cup_trial.sh plate_try ~/Downloads/act_close_plate_full_chunk600_model_1125/models 420 0 0 plate leftmost
# 컵 (보정 + 손목 정렬)
SPEED=1.0 ./cup_trial.sh cup_try ~/Downloads/act_cup_full_chunk600_model_1126/models 420 0 1 cup rightmost
# 젓가락 방향·위치 보정만 (모델 없음, 쥐지 않음)
REFINE_ONLY=1 SPEED=1.0 H0=0.10 ./cup_trial.sh stick_try /nonexistent 420 0 0 chopsticks leftmost
```

모델 폴더(`...model_1125/models` 등)는 저장소에 없다 (크기가 커서 Drive 로 공유). 쥠 판정은 끝 그리퍼 값: 컵 > 0.30 (0.37~0.46), 접시·빈손은 -0.04 ~ -0.05 (눈으로 확인해야 함).
