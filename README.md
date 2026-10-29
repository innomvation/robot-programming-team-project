# 자리 세팅 로봇 (Table Setting Robot)

> "1번 테이블 2명 세팅해 줘" — LIMO PRO + 로봇팔(OMX-F 예정)이 식기함에서 접시·컵·수저를 집어 식탁 자리에 놓는다.

로봇 프로그래밍(ROS 2) 기말 프로젝트 팀 저장소. 시연 범위는 **2명 세팅**, 가장 중요한 목표는 **운용 강건성**(안 멈추고 끝까지)이다.

| | |
|---|---|
| 기말 발표 | 2026-12-17(목) 13시, 20분 발표 + Live 데모 |
| 중간평가 | 2026-11-30(월), PPT + 동영상 |
| 팀 | 권혁신(Lead·환경), 유하민(월드), 김정후(인식), 송우주(잡기·데모) |

## 문서
설계 문서와 결정 기록은 **이 저장소가 기준**이다. Notion은 칸반·일정용.

| 문서 | 내용 |
|---|---|
| [CLAUDE.md](CLAUDE.md) | 팀·AI 공용 요약: 확정 결정, 환경, 규칙 |
| [docs/design/overview.md](docs/design/overview.md) | 시나리오, 시스템 구조, 기술 스택, 일정 |
| [docs/design/evaluation.md](docs/design/evaluation.md) | 교수님 평가 기준 요약 |
| [docs/design/learning-and-sim.md](docs/design/learning-and-sim.md) | 모방학습·강화학습, 카메라, 시뮬 물리 메모 |
| [docs/design/qna.md](docs/design/qna.md) | 교수님 예상 질문, 위험과 대응 |
| [docs/adr/README.md](docs/adr/README.md) | 설계 결정 기록 (ADR-1~7) |
| [docs/status/](docs/status/) | 날짜별 진행 기록 |
| [CONTRIBUTING.md](CONTRIBUTING.md) | 협업 규칙: 브랜치(`dev`), 커밋, PR |

## 폴더
```
.
├── table_setting_ws/   # 기말 프로젝트 ROS 2 워크스페이스 (src/ts_*, datasets, test_logs)
├── docs/               # 설계, 결정 기록, 진행 기록
├── archive/bt-homework # 제출 끝난 BT 과제 (보관, 태그 bt-homework-submitted)
└── .github/            # PR·이슈 템플릿
```

## 시작하기
```bash
git clone https://github.com/innomvation/robot-programming-team-project.git
cd robot-programming-team-project
git switch dev && git pull
```
작업은 `dev`에서 브랜치를 만들어 하고 PR도 `dev`로 연다. 자세한 것은 [CONTRIBUTING.md](CONTRIBUTING.md).
