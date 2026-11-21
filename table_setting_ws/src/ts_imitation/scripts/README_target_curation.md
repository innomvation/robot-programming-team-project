# Physical AI Manager 시범의 목표 물체 표시 시험

`curate_target_episode.py`는 Physical AI Manager에서 받은 **LeRobot 데이터셋**을 읽고, 한 에피소드에서 선택한 물체만 영상에 표시한다. 원본 `data/`, `meta/`, `videos/`는 수정하지 않는다. 현재 도구는 **녹화 후 정제용**이다. 실시간 ACT 입력과 BT 연결은 아직 구현하지 않았다.

## 입력과 실행 환경

- 입력: LeRobot `meta/info.json`, `data/.../episode_*.parquet`, `videos/.../episode_*.mp4`. 현재 한 카메라 영상만 지원한다.
- `annotate`: OpenCV와 Ultralytics가 설치된 Python 환경에서 실행한다.
- `export`: PyArrow와 LeRobot이 설치된 Python 환경에서 실행한다. 두 명령은 서로 다른 환경에서 실행해도 된다.
- 출력 폴더가 이미 있으면 멈춘다. 이전 결과나 원본을 덮어쓰지 않는다.

## 1. 한 에피소드에 목표 지정·표시

```bash
python curate_target_episode.py annotate \
  --dataset /path/to/omx_f_dataset \
  --episode 60 --object plate --outcome unknown \
  --model /path/to/plate_best.pt \
  --seed-frame 198 \
  --output /path/to/episode_60_review
```

`--seed-frame`은 **목표가 처음 보이고 클릭할 수 있는 프레임**이다. 명령을 실행하면 해당 프레임에 YOLO 후보 박스가 보인다. 목표 물체를 클릭하고 Enter를 누른다. 창을 쓰기 어려운 환경에서는 `--point 400 200`처럼 목표 박스 안의 좌표를 준다. 프레임 번호는 동영상 플레이어에서 먼저 확인할 수 있다. 처음부터 목표가 보이는 새 시범은 `--seed-frame 0`을 사용한다.

`--outcome success`는 **실제로 그 목표를 집어 들었음을 사람이 확인한 경우에만** 쓴다. `failure`나 기본값 `unknown`은 최종 학습용 내보내기에서 거부한다.

`--start-frame`과 `--stop-frame`으로 짧은 구간만 시험할 수 있다. 이때 출력의 `frame_index`는 원본 에피소드의 번호이고, `video_frame_index`는 새 영상 안의 번호다. 구간 시험 결과는 최종 학습용으로 자동 승인되지 않는다.

```bash
python curate_target_episode.py annotate \
  --dataset /path/to/omx_f_dataset \
  --episode 60 --object plate --model /path/to/plate_best.pt \
  --start-frame 190 --seed-frame 198 --stop-frame 260 \
  --point 400 200 --output /path/to/episode_60_short_review
```

집기가 끝나 물체가 그리퍼에 가려질 것이 확실한 프레임을 사람이 확인했다면 `--target-end-frame N`을 지정할 수 있다. 그 프레임 이후에는 목표 표시를 넣지 않는다. 실시간 ACT 실행에서도 **같은 시점 판단 방식**이 필요하다. 임의의 프레임을 넣어 누락 탐지를 숨기면 안 된다.

집기 전에 손목 카메라가 목표 물체에 충분히 접근해 이후 화면에서 목표가 사실상 하나로 좁혀지는 시범이라면, 다음처럼 **선택된 목표 박스의 화면 폭 비율**로 표시를 끝낼 수 있다. 예시는 목표 박스 폭이 화면 폭의 50% 이상인 상태가 3프레임 연속 관찰된 뒤, 다음 프레임부터 원본 영상을 사용하는 조건이다.

```bash
python curate_target_episode.py annotate \
  --dataset /path/to/omx_f_dataset \
  --episode 1 --object plate --outcome unknown \
  --model /path/to/plate_best.pt --point 100 330 \
  --handoff-width-ratio 0.50 --handoff-consecutive 3 \
  --output /path/to/episode_01_handoff_review
```

`--handoff-width-ratio`와 `--target-end-frame`은 함께 쓰지 않는다. 박스 크기는 **실제 거리나 파지 성공의 측정값이 아니다.** 검수자는 표시가 꺼지는 시점에 목표가 충분히 가까운지, 다른 같은 종류의 물체로 바뀌지 않았는지 확인해야 한다. 실시간 ACT 입력도 같은 카메라·YOLO 설정과 같은 종료 조건을 사용해야 한다. 표시가 꺼진 뒤 ACT는 현재 영상과 팔 상태만으로 동작하므로, 이 구간에서 여러 동일 물체가 다시 보이는 배치라면 목표를 계속 조건으로 전달하는 방법이 필요하다. `selection.json`과 `review.json`에 실제 종료 프레임(`cue_end_frame`)과 이유를 기록한다.

추적기가 목표를 잃으면 다른 물체를 임의로 선택하지 않는다. 검수자가 원본 영상의 특정 프레임에서 **같은 목표 물체**를 다시 확인한 후 다음처럼 보정한다.

```json
[{"frame": 236, "point": [550, 100]}]
```

이 내용을 JSON 파일에 저장하고 `--corrections /path/to/corrections.json`을 붙여 **새 출력 폴더**로 다시 실행한다. `review.json`과 `target_marked.mp4`를 다시 검사한다.

## 출력 확인

| 파일 | 내용 |
| --- | --- |
| `selection.json` | 원본 에피소드, 목표 종류, 모델, 선택 프레임·좌표, 학습용 구조 조건 |
| `frames.jsonl` | 프레임별 목표 박스·신뢰도·`selected`/`tracked`/`ambiguous`/`lost`/`after_target_handoff` 등 상태. 표시 종료 후 `target_visible`은 검사하지 않았으므로 `null`, `target_marked`는 `false` |
| `target_marked.mp4` | 목표로 선택한 물체에만 초록 테두리·중심점을 그린 영상 |
| `review_sheet.jpg` | 처음·선택·중간·마지막 프레임의 빠른 확인용 이미지 |
| `review.json` | 표시된 프레임 수와 검수해야 할 프레임 목록 |

`training_ready=true`는 **형식상의 최소 조건**이다. 목표가 실제 집은 물체와 일치하는지, 표시가 다른 물체로 바뀌지 않았는지, 접근 중 표시를 끄는 시점이 타당한지, 시범이 성공했는지는 사람이 영상을 끝까지 보고 확인해야 한다. 기존 영상처럼 시작 부분에서 카메라가 물체를 보지 못하면 `training_ready=false`가 된다.

## 2. 검수한 에피소드를 새 LeRobot 데이터셋으로 내보내기

전체 영상의 목표 표시를 사람이 확인하고, `training_ready=true`인 결과만 학습용으로 내보낸다.

```bash
python curate_target_episode.py export \
  --annotations /path/to/episode_01_review /path/to/episode_02_review \
  --output /path/to/omx_goal_dataset \
  --repo-id local/omx_goal_dataset --reviewed
```

`export`는 원본 Parquet의 관절 상태·행동을 같은 프레임 번호의 표시 영상과 묶어 **별도 LeRobot 데이터셋**을 만든다. 원본 영상과 Parquet의 프레임 수가 다르면 중단한다. 현재 팀 PC의 `lerobot 0.7.0` 환경에서 출력 형식은 **LeRobot v3.0**이다. 원본 v2.1 데이터셋은 그대로 보존된다.

원본 데이터셋을 다른 PC로 옮겨 `selection.json`에 적힌 절대 경로가 바뀌었다면 `export`에 `--source-dataset /new/path/to/original_dataset`을 추가한다.

늦게 선택했거나 추적이 끊긴 기존 영상으로 변환 경로만 시험할 때는 `--allow-test-only`를 사용할 수 있다. 결과에는 `TEST_ONLY.txt`가 생성되며 **최종 ACT 학습에 쓰면 안 된다**.

## 현재 범위와 다음 단계

- YOLO 박스만으로 같은 모양의 물체 둘을 언제나 구분할 수는 없다. 팔 카메라가 크게 움직이거나 물체가 가려지면 `ambiguous` 또는 `lost`로 남기고 검수한다.
- 추적된 목표 영상으로 ACT를 학습하려면 시범 시작 화면부터 목표가 보여야 한다. 기존 고정 배치 시범의 일부는 정제 코드 시험용이며, 새로운 불규칙 배치의 성공 사례가 아니다.
- 실물 ACT에도 같은 `draw_target` 규칙, 목표 ID 추적, 목표 상실 시 정지 규칙을 연결해야 한다. 이 프로그램의 영상 생성만으로 로봇이 새 목표를 집지는 않는다.
