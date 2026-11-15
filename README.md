# 자리 세팅 로봇 (Table Setting Robot)

> "3번 테이블 2명 세팅해 줘" — 노트북으로 주문하면, 바퀴 달린 로봇(LIMO PRO)이 로봇팔(OMX-F)로 식기함에서 접시·컵·수저를 집어 식탁 자리에 놓는다.

로봇 프로그래밍(ROS 2) 기말 프로젝트 팀 저장소다. 설계 문서와 결정 기록은 **이 저장소가 기준**이고, Notion은 칸반·일정용이다.

![4컷 시나리오: 1. 식기함을 향해 출발 → 2. 식기함에서 식사 도구 집기 → 3. 테이블로 이동 → 4. 세팅 완료](docs/assets/scenario-storyboard.jpg)

*그림: 데모 시나리오 4컷 만화 (유하민, 2026-11-03, [PR #31](https://github.com/innomvation/robot-programming-team-project/pull/31)). 실제 데모는 미니어처 식당에서 한다.*

## 한눈에 보기

| 항목 | 내용 |
|---|---|
| 무엇 | 식당에서 손님 자리에 식기를 차려 주는 이동 로봇 (데모는 식탁 3개 이상인 미니어처 식당) |
| 하드웨어 | AgileX LIMO PRO (Jetson Orin Nano) + ROBOTIS OMX-F 로봇팔 (닿는 거리 400 mm, 가반 250 g) |
| 소프트웨어 | ROS 2 (개발 데스크탑 Jazzy / 로봇 안 Humble), Nav2, Behavior Tree, YOLO, ACT 모방학습 |
| 중간평가 | 2026-11-30(월), PPT + 영상 |
| 기말 발표 | 2026-12-17(목) 13시, 20분 발표 + Live 데모 |
| 가장 중요한 목표 | **운용 강건성** — 기능을 늘리기보다 안 멈추고 끝까지 해내기 |

ROS 버전이 둘인 이유: LIMO 로봇 안은 Humble이고, OMX-F 공식 패키지는 Jazzy용이다. 그래서 팔은 LIMO 위 Docker 컨테이너(Jazzy)에서 돌린다 ([CLAUDE.md](CLAUDE.md) "환경").

## 어떻게 동작하나

식당 지도와 식탁·식기함 위치는 미리 등록해 둔다. 데모 도입부에서는 테이블 배치를 바꾸고, 로봇이 바뀐 곳만 지도를 고치는 장면을 보여 줄 계획이다 (방법은 조사 중). 그다음 주문이 들어오면 로봇은 아래 순서를 **물건 × 자리** 수만큼 반복한다. 괄호 안은 그 단계에 쓰는 기술이다.

1. **주문 받기** — 노트북에서 "3번 테이블 2명" 입력 (터미널 명령 → ROS 토픽 `/ts/order`)
2. **식기함으로 이동** — 지도 위 목표점까지 스스로 주행 (Nav2: ROS 표준 자율주행 도구)
3. **위치 맞추기** — 바닥의 노란 테이프를 앞 카메라로 보고 식기함과 5 cm 거리·방향을 맞춤 (`AlignToStation`, [ADR-9](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/adr/README.md))
4. **찾기** — 그리퍼 위 소형 USB 카메라(손목 카메라)로 목표 식기를 찾는다. 이 카메라에는 깊이가 없어서, YOLO로 찾은 위치를 높이를 아는 평면에 투영해 3D 위치를 계산한다 (YOLO 물체 탐지 + 평면 투영, 카메라-팔 보정 필요. [설계 개요 최신판](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/overview.md) "기술 스택"). LIMO 본체의 앞 깊이 카메라는 식탁 찾기(ADR-2)와 위치 맞추기에 쓴다. 같은 문서의 시나리오 5단계에는 아직 "2D 박스 + 깊이 → 3D"라고 적혀 있어 확인 필요
5. **집기** — 물건마다 따로 배운 동작으로 집어 듦. 순서는 접시 → 컵 → 수저 (ACT 모방학습: 사람이 리더 팔로 보여 준 시범을 따라 하도록 학습한 모델)
6. **자리로 이동** — 집은 채로 식탁 옆 자리 앞까지 주행 (Nav2 + 팔 이동 자세 유지)
7. **놓기** — 계산한 자리 위치(접시 가운데·수저 오른쪽·컵 왼쪽 위)에 방향을 맞춰 놓음 (자리 좌표 계산, ADR-3·ADR-8). 1인 자리 크기는 ADR-3(최종 식탁 80×60 cm 기준)이 40×30 cm, [ADR-8](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/adr/README.md) 11/2 변경이 "약 40 × 40 cm"(11/5 데모용 간이 식탁을 잰 값, 설계 개요 표)라서 최종 시연 값은 확인 필요
8. **완료 확인·복귀** — 자리마다 빠진 식기가 없는지 보고 빠진 것만 다시 놓은 뒤 홈으로 (YOLO 세트 확인 + Nav2)

이 순서 전체와 실패 처리(다시 시도, 다음 물건으로 넘어가기, 사람 부르기)는 **Behavior Tree**(작업 순서를 나무 모양으로 묶는 방법, py_bt_ros)가 맡는다. 반면 실제 이동·찾기·집기·놓기는 각 담당자가 만드는 ROS 액션 서버가 한다. 출처: [설계 개요 최신판](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/overview.md), [BT README](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/README.md) (둘 다 아직 `dev`에 안 합쳐진 PR 브랜치).

```mermaid
flowchart TD
    order["노트북: 주문 입력"] --> bt["작업 관리: Behavior Tree"]
    bt --> nav["이동: Nav2 + 위치 맞추기"]
    bt --> find["찾기: YOLO + 평면 투영"]
    bt --> pick["집기: ACT 모방학습"]
    bt --> place["놓기: 자리 좌표 계산"]
    bt --> check["완료 확인: YOLO 세트 수"]
    nav --> limo["LIMO PRO: 바퀴, 라이다, 앞 깊이 카메라"]
    find --> cam["손목 USB 카메라 (깊이 없음)"]
    pick --> arm["OMX-F 팔: LIMO 위 Docker"]
    place --> arm
    pick -.-> gpu["데스크탑 GPU: 학습한 모델 계산"]
```

## 지금 어디까지 됐나 (2026-11-16 기준)

"됨"은 실물이나 시뮬에서 확인한 기록이 있다는 뜻이다. 열린 PR은 아직 `dev`에 합쳐지지 않은 작업이다.

| 부분 | 담당 | 상태 | 근거 |
|---|---|---|---|
| 전체 순서 (BT) | 권혁신 | 진행 중 — 가짜 서버로 처음부터 끝까지 확인, 진짜 서버 연결 전 | [#45](https://github.com/innomvation/robot-programming-team-project/pull/45) (열림) |
| 이동 (Nav2)·위치 맞추기 | 권혁신 | 아직 — 실물은 거리 명령 이동만 확인, Nav2 목표점·테이프 맞추기는 미구현 | [#40](https://github.com/innomvation/robot-programming-team-project/pull/40) 시나리오 표 (열림) |
| 인식 — 의자·식탁 | 김정후 | 됨 (시뮬 카메라 영상에 박스 표시, 사전학습 YOLO) | [#18](https://github.com/innomvation/robot-programming-team-project/pull/18) (합쳐짐) |
| 인식 — 접시·컵·젓가락 | 김정후 | 진행 중 — 모델·노드 PR 열림, 실물 성능 미검증 | [#46](https://github.com/innomvation/robot-programming-team-project/pull/46) (열림) · [#43](https://github.com/innomvation/robot-programming-team-project/pull/43) (열림) · [#37](https://github.com/innomvation/robot-programming-team-project/pull/37) (열림) |
| 집기 — 컵·접시 (ACT) | 송우주 (서버: 김정후) | 진행 중 — 11/11 실물 첫 자율 실행에서 접시 1회 집음, 컵 실패. 11/13 시범(물건당 21개)으로 11/14에 다시 학습, 실물 성공률은 아직 안 잼 | [#44](https://github.com/innomvation/robot-programming-team-project/pull/44) (합쳐짐, 11/11 `dev`) · [#49](https://github.com/innomvation/robot-programming-team-project/pull/49) (열림), 11/14 학습 결과는 저장소 밖(팀 Discord) |
| 집기 — 숟가락·젓가락 (ACT) | 유하민 (서버: 김정후) | 진행 중 — 11/13 시범(물건당 21개)으로 11/14에 학습, 실물 성공률은 아직 안 잼 | 11/14 학습 결과는 저장소 밖(팀 Discord). 저장소 기록은 확인 필요 |
| 놓기 | 김정후 (자리 좌표: 권혁신) | 아직 — 놓기 서버 없음. 스크립트로 컵 자리에 놓기는 실물 1회 (11/3) | [11/3 기록](docs/status/2026-11-03.md) |
| 완료 확인 | 김정후 | 아직 — 미구현 | [#40](https://github.com/innomvation/robot-programming-team-project/pull/40) 시나리오 표 (열림) |
| 시뮬 (Webots) | 권혁신 | 됨 — 정해진 동작으로 집기·이동·놓기, 2자리 세팅 5번 중 2번 성공 (10/30) | [#17](https://github.com/innomvation/robot-programming-team-project/pull/17) · [#28](https://github.com/innomvation/robot-programming-team-project/pull/28) · [#48](https://github.com/innomvation/robot-programming-team-project/pull/48) (모두 합쳐짐) |
| 실물 연결 | 권혁신 | 진행 중 — 시뮬 코드로 실물 바퀴·팔 구동, 컵 1개 옮기기 55.7 s (11/3). 데스크탑 BT ↔ LIMO 연결은 미확인 | [#27](https://github.com/innomvation/robot-programming-team-project/pull/27) · [#32](https://github.com/innomvation/robot-programming-team-project/pull/32) (모두 합쳐짐) |

날짜별 자세한 경과는 [진행 기록 목록](docs/status/README.md)에 있다.

## 팀

2026-11-08에 중간평가까지의 일을 큰 덩어리 4개로 다시 나눴다. 아래는 그 최신 분담이다 (출처: [`docs/status/2026-11-06-demo-scenario.md` 4-1절](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/status/2026-11-06-demo-scenario.md), PR #40).

| 이름 | GitHub | 맡은 부분 | 하는 일 |
|---|---|---|---|
| 권혁신 (팀장) | innomvation | 통합 + 이동 | 시나리오, BT, 명령 입력, 지도·자리 좌표, Nav2 이동, 위치 맞추기, 실물 반복 시험, 저장소·PR 리뷰 |
| 김정후 | alzz16 | 팔 + 눈 | 물체 찾기, 학습한 정책을 집기 서버로 묶기, 놓기, 완료 확인 |
| 송우주 | 2024130020 | 모방학습: 컵·접시 + 스피커 | 시범 녹화 → 학습 → 실물 성공률. 스피커 설치·설계 전부 (11/16) |
| 유하민 | galaxyeyes2222-lgtm | 모방학습: 수저 | 숟가락·젓가락 시범 녹화 → 학습 → 실물 성공률 |

스피커 담당은 11/16 팀장 결정이다 (출처: [`docs/design/applied-practices.md` 1-1절](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/applied-practices.md), PR #40). [CLAUDE.md](CLAUDE.md)의 팀 표도 같은 분담이다. GitHub 이름은 각자 올린 PR과 진행 기록의 작성자 표기를 맞춰 본 것이다. 11/8 전 역할(월드·인식·잡기)은 [10/26 기록](docs/status/2026-10-26.md)에 남아 있다.

## 문서 길잡이

**처음 왔다면**
- [docs/README.md](docs/README.md) — 문서 전체 목록과 읽는 순서, 결정(ADR) 한눈에 보기
- [설계 개요](docs/design/overview.md) — 시나리오, 시스템 구조, 기술 스택, 주차별 일정 (최신판은 [PR #40 브랜치](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/overview.md))
- [평가 기준](docs/design/evaluation.md) — 교수님이 공지한 배점과 평가 의도

**왜 이렇게 정했나 (결정)**
- [설계 결정 기록 ADR](docs/adr/README.md) — 식탁 크기, 마커 없는 인식, BT 등 결정마다 대안과 이유 (ADR-9는 [PR #40 브랜치](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/adr/README.md)에 있음)
- [학습·시뮬 설계 메모](docs/design/learning-and-sim.md) — 모방학습·강화학습·카메라·물리 설정을 어떻게 볼지

**직접 돌려 보려면 (설치·실행)**
- [시뮬 설치](docs/setup/sim_install.md) — Webots LIMO + OMX-F 시뮬을 처음 까는 순서
- [시뮬 코드로 실물 LIMO 움직이기](docs/setup/sim_code_on_real_limo.md) — 같은 스크립트를 실물에 보내는 방법
- [LIMO 위 OMX 팔 원격 조종](docs/setup/limo_omx_teleop.md) — 리더·팔로워 팔 설정과 고장 대처
- [모방학습 README](table_setting_ws/src/ts_imitation/README.md) — 시범 녹화 → 학습 → 실물 실행

**그동안 무슨 일이 있었나 (진행 기록)**
- [진행 기록 목록](docs/status/README.md) — 날짜별 기록을 최신순으로 한 줄씩

**같이 일하려면 (규칙)**
- [CONTRIBUTING.md](CONTRIBUTING.md) — 브랜치(`dev`), 커밋, PR 규칙. 커밋·PR에 AI 표시 금지
- [CLAUDE.md](CLAUDE.md) · [AGENTS.md](AGENTS.md) — 팀원과 AI가 함께 보는 프로젝트 요약과 작업 순서

## 폴더

```
.
├── table_setting_ws/   # 기말 프로젝트 ROS 2 워크스페이스 (src/ts_* 패키지, 지도, 패치)
├── docs/               # 설계(design), 결정(adr), 설치(setup), 진행 기록(status)
├── scripts/            # OMX-F Gazebo 시뮬 설치 스크립트
├── archive/bt-homework # 제출 끝난 BT 과제 (보관, 태그 bt-homework-submitted)
└── .github/            # PR·이슈 템플릿
```

## 패키지 (`table_setting_ws/src/`)

| 패키지 | 한 줄 설명 | 담당 | 상태 | README |
|---|---|---|---|---|
| `ts_bringup` | Sprint 01 통합 launch (Webots 월드 / Gazebo 팔) | 권혁신 | 있음 (Sprint 01용) | [README](table_setting_ws/src/ts_bringup/README.md) |
| `ts_webots_sim` | Webots LIMO + OMX-F 통합 시뮬, 실물 모드 스크립트 | 권혁신 | 있음 | [README](table_setting_ws/src/ts_webots_sim/README.md) |
| `ts_imitation` | ACT 모방학습: 녹화·변환·학습·실물 실행기 | 권혁신 → 송우주·유하민이 같이 씀 | 있음 | [README](table_setting_ws/src/ts_imitation/README.md) |
| `ts_perception` | YOLO 인식 (지금은 의자·식탁 노드 1개) | 김정후 | 일부 | [README](table_setting_ws/src/ts_perception/README.md) |
| `ts_manipulation` | 실물 OMX 팔 점검·복구 도구 (`omx_tools`) | 김정후 (도구 작성: 권혁신) | 일부 | [README](table_setting_ws/src/ts_manipulation/README.md) |
| `ts_navigation` | Nav2 이동·위치 맞추기 (계획) | 권혁신 | 아직 없음 | [README](table_setting_ws/src/ts_navigation/README.md) |
| `ts_task_manager` | 자리 세팅 Behavior Tree | 권혁신 | PR [#45](https://github.com/innomvation/robot-programming-team-project/pull/45) 열림 | [PR 브랜치 README](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/README.md) |
| `ts_interfaces` | 팀 공용 액션·서비스 정의 | 권혁신 | PR [#45](https://github.com/innomvation/robot-programming-team-project/pull/45) 열림 | — |

## 시작하기

```bash
git clone https://github.com/innomvation/robot-programming-team-project.git
cd robot-programming-team-project
git switch dev && git pull
```
작업은 `dev`에서 브랜치를 만들어 하고 PR도 `dev`로 연다. 자세한 것은 [CONTRIBUTING.md](CONTRIBUTING.md).

시뮬을 처음 돌린다면 [docs/setup/sim_install.md](docs/setup/sim_install.md)를 따라 설치한다.
Webots R2025a, webots_ros2, Jazzy 패치를 적용한 webots_ros2_limo 순서로 깐다.
