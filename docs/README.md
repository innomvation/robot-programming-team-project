# 문서 목록

이 폴더에는 자리 세팅 로봇의 설계, 결정, 설치 방법, 날짜별 진행 기록이 있다. 설계 문서와 결정 기록은 이 저장소가 기준이고, Notion은 칸반·일정용이다. 프로젝트를 처음 본다면 저장소 첫 화면 [README](../README.md)부터 읽는다.

## 읽는 순서 (처음 온 사람)

1. [저장소 README](../README.md) — 무엇을 만드는지, 어떻게 동작하는지, 지금 어디까지 됐는지 (3분)
2. [design/overview.md](design/overview.md) — 시나리오, 시스템 구조, 기술 스택, 일정
3. [adr/README.md](adr/README.md) — 왜 그렇게 정했는지 (아래 "결정 한눈에 보기"가 요약)
4. [design/evaluation.md](design/evaluation.md) — 교수님 평가 기준. 무엇을 잘해야 점수가 나오는지
5. [status/README.md](status/README.md) — 날짜별 진행 기록 목록 (최신순)

## 결정 한눈에 보기 (ADR)

ADR(Architecture Decision Record)은 "무엇을, 어떤 대안 중에서, 왜 골랐나"를 남기는 결정 기록이다.

> 아래 표는 [PR #40](https://github.com/innomvation/robot-programming-team-project/pull/40) 브랜치(`docs/lead-scenario-schedule`)의 [`docs/adr/README.md`](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/adr/README.md)를 요약했다. 이 브랜치가 `dev`보다 새롭다. 그래서 ADR-9와 ADR-1의 높이 확정(11/11)은 아직 `dev`의 [adr/README.md](adr/README.md)에 없다. 결정 내용과 이유는 원문을 본다.

| 번호 | 결정 한 줄 | 상태 |
|---|---|---|
| ADR-1 | 식탁은 직접 만든 낮은 식탁 80×60 cm 3개, 윗면 높이 16 cm | 채택 (높이 11/11 확정) |
| ADR-2 | 식탁 찾기·번호는 마커 없이 먼저 시도 (YOLO + 깊이), 부족하면 상판 중앙 마커 1개 | 실험 중 |
| ADR-3 | 자리 위치는 식탁 위치·방향으로 계산 (자리 마커 없음) | 채택 |
| ADR-4 | 로봇이 설 위치: 자리 정면 접근 vs 팔 도달 영역 기반 계산을 비교 | 비교 예정 |
| ADR-5 | 작업 관리는 Behavior Tree (py_bt_ros) | 채택 |
| ADR-6 | 식기 인식은 YOLO (식기에 마커를 붙이지 않음) | 채택 (학습 데이터 수집 필요) |
| ADR-7 | 식탁 3개를 오른쪽 벽에 붙여 한 줄로, 식기함은 왼쪽 벽 | 채택 (10/22 변경) |
| ADR-8 | 자리 안 배치: 접시 가운데, 수저 오른쪽, 컵 왼쪽 위 | 채택 (10/31, 11/2 접시 14 cm로 변경) |
| ADR-9 | 모방학습 시범은 시연과 같은 배치 하나(식기함 60×40 cm, 윗면 16 cm, LIMO와 5 cm)에서 찍는다 | 채택 (11/11) |

## design/ — 설계

| 문서 | 내용 |
|---|---|
| [overview.md](design/overview.md) | 설계 기준 문서: 시나리오, 기능 우선순위, 시스템 구조, 기술 스택, 일정, 구매 목록 (최신판은 [PR #40 브랜치](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/overview.md)) |
| [evaluation.md](design/evaluation.md) | 교수님 평가 기준 요약 (원본 Notion 공지가 삭제 예정이라 보관) |
| [learning-and-sim.md](design/learning-and-sim.md) | 학습·시뮬 설계 메모: 모방학습(ACT), 강화학습, 카메라, 물리·모터 사양 (10/30) |
| applied-practices.md | 다른 로봇 과제에서 가져와 적용하는 것 목록 — 아직 [PR #40 브랜치](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/design/applied-practices.md)에만 있음 |

## setup/ — 설치·실행

| 문서 | 내용 |
|---|---|
| [sim_install.md](setup/sim_install.md) | Webots LIMO + OMX-F 시뮬 처음 설치 (원래 저장소 README에 있던 절) |
| [sim_code_on_real_limo.md](setup/sim_code_on_real_limo.md) | 시뮬 스크립트를 그대로 실물 LIMO에 보내기 (`ROBOT_MODE=real`), 따라 하기 |
| [limo_omx_teleop.md](setup/limo_omx_teleop.md) | LIMO 위 OMX 리더·팔로워 원격 조종 설정, 과부하 등 고장 대처, 도구 목록 |
| [real_measurements.md](setup/real_measurements.md) | 실물 환경 측정표 (시뮬 치수를 실물과 맞추기 위한 표) |
| [omx_sim.md](setup/omx_sim.md) | OMX-F 팔 단독 Gazebo + MoveIt 2 시뮬 설치 (10/29부터 Webots 통합 시뮬로 대체) |

## 그 밖의 폴더

- [status/](status/README.md) — 날짜별 진행 기록. 목록은 [status/README.md](status/README.md)
- [assets/](assets/) — 문서에 쓰는 그림 (4컷 시나리오 만화 등)
