# 실시간 목표 표시 + ACT 실행 (접시, 시험용)

> **TEST_ONLY.** 모델(`models/plate_target_act_35x20k`)은 로봇에 정책을 보내 본 적이 없다. 이 문서의 도구는 LIMO 없이
> 이 PC에서 검증했지만 **실물 LIMO에서는 아직 한 번도 돌려 보지 않았다.** 실물 시험은 반드시 권혁신 입회 아래
> `DRY_RUN` → 6초 → 전체 순서로만 한다. OMX 어깨(ID12)에 과부하 증상이 있었으므로 팔을 편 채 오래 두지 않는다.

## 구조

```
LIMO (Jazzy 컨테이너)                         우분투 노트북 (ssh로 LIMO 연결, 오프라인 LAN)
 /wrist_cam/image/compressed                    act_target_server.py
        │  act_client.py --stream                ├─ 영상 포트  PORT+1 : 매 프레임 JPEG 수신 → YOLO 추적·표시 → 상태 회신
        ├────────── JPEG 매 프레임 ─────────────►│
        ├── 상태+요청 (PORT) ────────────────────►├─ 제어 포트  PORT   : 표시된 최신 프레임으로 ACT 추론
        ◄── 행동 묶음 / 멈춤 요청 ────────────────┘
 팔 제어 (act_client가 안전장치 적용)
```

ACT는 2초에 한 번만 영상을 요청하지만, 학습 영상은 30 fps로 매 프레임 추적한 표시였다. 그래서 노트북이 영상을 **매 프레임**
받아 목표를 추적하고, 요청이 오면 가장 최근에 표시된 프레임으로 추론한다.

## 표시 규칙 (학습 데이터와 같다: `target_marking.py`)

- 시작(첫 요청) 프레임에서 접시 YOLO 박스(conf 0.20, imgsz 960) 중 **중심 x가 가장 왼쪽**인 것을 목표로 고른다.
- 이후 같은 개체를 이어 추적한다. 놓치거나 모호하면 다른 접시로 바꾸지 않고 멈춘다.
- 목표 박스 폭이 화면 폭의 40% 이상인 프레임이 3번 이어지면 다음 프레임부터 표시를 끄고 다시 켜지 않는다.
  영상상 접근 지표일 뿐 실제 거리나 쥠 판정이 아니다.
- **학습과 다른 점 하나:** 탐지가 잠깐(기본 5프레임 ≈ 0.17초) 끊겨도 직전 박스를 유지한다(`--max-missed`, 0이면 학습 규칙 그대로).
  JPEG 압축 때문에 신뢰도가 한 프레임 임계값 아래로 떨어져 멀쩡한 추적이 끊기는 것을 막으려는 것이다.
  그 결과 학습 기록에서는 분실로 남은 일부 영상도 실시간에서는 이어질 수 있다.

## 멈추는 조건

서버가 `stop`을 돌려주거나, 클라이언트가 아래를 감지하면 그 자리에 멈춘다. 기존 안전장치(관절 한계, 스텝 제한, 막힘 감지, 신호 끊김, 시간 제한)는 그대로다.

| 상황 | 동작 |
| --- | --- |
| 시작 화면에서 접시를 못 찾음 | 서버가 `target_no_target`으로 멈춤 요청 |
| 목표를 놓침/후보 모호(`lost`, `ambiguous`) | 클라이언트가 상태 신호로 즉시 멈춤 |
| 영상 스트림 끊김, 상태 신호 0.5초 이상 없음 | 클라이언트 멈춤 |
| 서버가 받은 프레임이 0.5초보다 오래됨 | 서버가 `stream_stale`로 멈춤 요청 |

## 노트북 준비 (인터넷 없는 환경이면 미리 해 둔다)

- Python 3.12, `torch`(GPU면 CUDA판), `lerobot==0.7.0`, `ultralytics`, `opencv-python`, `pyarrow`. 이 PC에서는 `lerobot`과 `ultralytics`를 서로 다른 conda 환경에 따로 설치해 두었으므로, **노트북에는 한 환경에 둘 다 설치해야 한다.**
- 모델 파일: 이 브랜치를 받고 `git lfs pull`(LFS 없이 clone하면 `model.safetensors`가 포인터 파일로 남는다) 또는 USB로 복사.
  - ACT: `table_setting_ws/src/ts_imitation/models/plate_target_act_35x20k/` (폴더 전체)
  - YOLO: `table_setting_ws/src/ts_perception/models/plate_yolo11n_100e_best.pt`
- 첫 실행에 torchvision이 ResNet18 가중치를 내려받으려 할 수 있다. 캐시가 없으면 미리 받아 둔다(미확인).
- 방화벽에서 `5555`, `5556`(TCP)을 LIMO에 연다.
- GPU가 없으면 `--device cpu`로 돌아가지만 속도가 느려 추적 fps가 떨어진다. 서버가 15 fps 미만이면 경고를 낸다.

## 실행 순서

### 0. 로봇 없이 점검 (노트북 단독, 추천)

```bash
cd table_setting_ws/src/ts_imitation/scripts
python3 act_target_server.py ../models/plate_target_act_35x20k --yolo ../../ts_perception/models/plate_yolo11n_100e_best.pt --preview
# 다른 터미널: 녹화 에피소드를 LIMO처럼 흘려 넣는다 (ROS·로봇 불필요)
python3 replay_limo_stream.py --video <에피소드 mp4> --parquet <에피소드 parquet>
```

표시 상태 변화, 표시 종료 프레임, 사람 시범 대비 오차를 출력한다. `--preview` 창에서 초록 박스가 왼쪽 접시에 붙는지 본다.

### 1. 노트북에서 서버 시작

```bash
python3 act_target_server.py ../models/plate_target_act_35x20k --yolo ../../ts_perception/models/plate_yolo11n_100e_best.pt \
        --preview --record ~/target_run_001
```

`--record`는 표시된 영상(`target_marked.mp4`)과 프레임별 기록(`frames.jsonl`)을 남긴다(Ctrl+C로 끝내야 mp4가 완성된다).

### 2. LIMO에서 클라이언트 (먼저 DRY_RUN)

```bash
docker cp act_client.py open_manipulator:/tmp/
# 노트북 IP는 LAN에서 실제 주소로 바꾼다. 과거 문서의 100.96.240.111은 당시 예시다.
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; DRY_RUN=1 python3 /tmp/act_client.py NOTEBOOK_IP --stream --duration 10'
```

`DRY_RUN=1`은 팔에 명령을 보내지 않으므로 **목표 선택과 표시 영상만 확인**할 수 있다. 팔이 움직이지 않으니 접근·표시 종료는 이 단계에서 볼 수 없다.
노트북 `--preview` 창에서 **왼쪽 접시에 초록 박스가 붙었는지**부터 확인한다. 아니면 중단하고 배치·카메라를 고친다.

### 3. 6초 → 전체 (권혁신 입회)

`DRY_RUN`을 빼고 `--duration 6`으로 먼저 돌린 뒤, 문제가 없으면 시간을 늘린다. 리더 텔레오퍼레이션은 꺼져 있어야 한다.

## 이 PC에서 확인한 것 / 하지 못한 것

확인 (Windows, RTX 5070 Ti, 녹화 에피소드 재생):

- 학습 데이터 기록과 비교(`replay_target_marker.py`): 압축 없이 6개 영상 모두 프레임별 상태·박스(IoU 1.0)·표시 종료 프레임이 일치. 허용치 0이면 학습 규칙과 완전히 같다.
- JPEG 품질 90/75로 압축하면(카메라 JPEG 흉내) 12회 중 11회 표시 종료 프레임이 같고 1회는 1프레임 일찍 끝남. 허용치 없이 학습 규칙 그대로면 한 영상(`single_05_40`)에서 110프레임에 한 프레임 탐지 공백으로 분실 처리됐다.
- 서버 전체 경로(`replay_limo_stream.py`): 30 fps 추적, 목표 선택, 표시 종료, 목표 분실 시 `target_lost` 멈춤 요청 동작.
- 클라이언트(`act_client.py --stream`): ROS를 가짜로 대체해 서버와 연결, DRY_RUN에서 목표 분실 시 즉시 멈춤 동작.

확인하지 못함:

- **실제 LIMO, 실제 카메라, 실제 팔.** `act_client.py`의 ROS 부분은 가짜 모듈로만 돌렸다.
- 우분투 노트북 환경에서의 설치·속도·네트워크 지연.
- 모델이 표시된 영상을 보고 실제로 왼쪽 접시를 집는지, 쥐는지, 안전하게 이동 자세를 유지하는지.
  재생 시험의 "사람 시범 대비 오차"는 녹화된 시범 프레임을 넣은 것이고 로봇이 움직인 결과가 아니다.
- 서버는 접시 한 종류만 다룬다. 컵·젓가락·숟가락의 같은 방식 모델은 없다.
