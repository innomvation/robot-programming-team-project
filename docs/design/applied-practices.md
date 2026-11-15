# 다른 곳에서 가져와 적용하는 것 (11/16 조사)

회사·논문·대회가 실제로 쓰는 방식을 찾아서 우리 프로젝트에 적용하기로 한 목록이다 (11/16 팀장: "적용할 수 있는 것은 다 적용").
이 파일이 기준이다. 항목을 끝내면 상태를 고친다. 출처 링크의 인용은 요약 도구로 읽은 것이라, 발표 자료에 쓰기 전에 원문을 한 번 대조한다.

상태: ✅ 적용함 / 🔧 진행 중 / ⬜ 아직 / ❓ 팀장 결정 필요

## 1. 서비스·BT (자리 세팅 로봇 전체)

이동 로직과 BT 그림: [`movement-and-bt.md`](movement-and-bt.md)

| # | 적용할 것 | 상태 | 어디에 | 근거 |
|---|---|---|---|---|
| S1 | 실패 원인에 따라 다르게 다시 시도 + 남은 작업 순서 다시 짜기(리플랜). 예: 집기 실패 → 물러났다가 다시 들어오기 → 다음 후보, 식기함에 없는 물건·막힌 자리는 미루기, 시간이 모자라면 우선순위 낮은 것부터 빼기, 마지막에 빠진 것 다시 가져오기 | ✅ (가짜 서버 `test_replan.sh` 10개 통과, 실물 ⬜) | BT `PlanAttempt`, `Replan`, `ForEachTask`, `CheckAndRequeue` (PR #45 커밋 29cab33). 설명: [`movement-and-bt.md`](movement-and-bt.md) 5절 | RoboCup 규정 "skip or defer subtasks" https://github.com/RoboCupAtHome/RuleBook/blob/master/pages/general_rules/ContinueRules.tex |
| S1-a | 이전 동작이 멈춘 것을 확인한 뒤 다음 명령 (정지 보장). 팔 정리 실패는 중단하고 사람 확인 전까지 안 움직임 | ✅ (가짜 서버 `test_safety.sh` 9개 통과, 진짜 서버 ⬜) | BT `MotionLock`, `TimedAction`, `SafeArm`, 설정 `stop_confirm_timeout_s` 5초 (PR #45 커밋 09a140c) | PR #45 팀원 리뷰 (송우주 1·2번) |
| S1-b | 식기함 앞 서는 자리 2곳(접시 자리 `holder_a`, 컵·수저 자리 `holder_b`)을 BT에 반영 | ✅ (좌표는 가짜. 컵은 `holder_b`, 11/16 팀장 확정) | `places.yaml` `holder_spots`, 설정 `item_spot` (PR #45 커밋 29cab33) | ADR-9 6번 |
| S2 | 모든 기다림에 시간 제한 | ✅ | BT `timeouts_s` (PR #45) | Pudu 서빙로봇 180초 자동 완료 https://academy.pudutech.com/en/docs/bei-la-cao-zuo-zhi-nan |
| S3 | 도움 요청은 무엇을 해 달라고 구체적으로 말하기 | ✅ 문장 발행 / ⬜ 스피커 (담당 송우주, 아래 1-1) | BT `ask_help` → `/ts/say` (PR #45) | 구체적 요청이 더 효과적 https://roboticsproceedings.org/rss10/p24.html |
| S4 | 도움을 받은 뒤 끝났는지 로봇이 확인 | ⬜ (중단 잠금에 대한 사람 확인 신호만 있음) | 있는 것: 잠금(정지 확인 실패·팔 정리 실패)을 사람이 `/ts/human_ok`로 푸는 신호 (PR #45). 이 신호는 "사람이 로봇을 봤다"는 뜻일 뿐, 도움 뒤 물건이 놓였는지 로봇이 확인하지는 않는다. 없는 것: 도움 요청 뒤 자리를 다시 확인하는 단계 (완료 확인 서버 필요) | RoboCup 규정 "must not assume success without confirmation" (S1과 같은 파일) |
| S5 | 주문마다 결과 기록: 성공률, 자리당 시간, 도움 횟수, 단계별 실패 | ✅ | BT `ReportDone` → `~/.ros/ts_runs/runs.jsonl` (PR #45) | https://ar5iv.labs.arxiv.org/html/2401.01474 , https://ar5iv.labs.arxiv.org/html/2105.03242 |
| S6 | 자체 채점표: 집기 +50, 놓기 +100, 전부 성공 +250, 도움 −100, 놓다가 실패 −40 (임시) | ✅ | BT 설정 `score` (PR #45) | RoboCup Set the Table 채점표 https://github.com/RoboCupAtHome/RuleBook/blob/master/scoresheets/old/SetTable.tex |
| S7 | "제대로 세팅됨" 기준을 숫자로: 접시 가운데, 수저 오른쪽(숟가락 안쪽·젓가락 바깥쪽), 컵 왼쪽 위(ADR-8), 물건 사이 간격 | ⬜ (허용 오차 cm 정해야 함) | `docs/design/evaluation.md`, 완료 확인 서버 | 수저 순서 https://digitalchosun.dizzo.com/site/data/html_dir/2016/03/30/2016033011410.html , 5 cm 규칙 https://github.com/RoboCupAtHome/RuleBook/blob/master/tasks/PickAndPlaceChallenge.tex |
| S8 | 집은 직후 식기함에 그 물건이 남았는지 카메라로 확인, 남았으면 다시 집기 | ⬜ | 인식 서버(김정후) + BT | https://ar5iv.labs.arxiv.org/html/1809.03210 |
| S9 | 든 뒤 한 번 더 닫아 보기 또는 모터 전류로 쥠 확인 (그리퍼 값만으로는 틀릴 수 있음) | ⬜ (빈손 그리퍼 값 측정이 먼저) | 집기 서버 | https://arxiv.org/pdf/2003.02427 |
| S10 | 사람이 한 자리를 세팅하는 시간을 직접 10번 재서 기준값으로 | ⬜ | 발표 자료 | 공개 수치를 찾지 못함 |
| S11 | 벽 있는 바구니로 한 자리 4개를 한 번에 나르기 | ❓ 보류 (11/29쯤 다시 봄) | - | RoboCup 쟁반 가산점 https://github.com/RoboCupAtHome/RuleBook/blob/master/scoresheets/old/Restaurant.tex |
| S12 | 수저를 손잡이가 일정한 방향으로 나오게 꽂는 거치대 | ❓ (지금 결정은 방향 고정 안 함. 숟가락이 계속 안 되면 다시 봄) | 식기함 | PR2도 숟가락에서 가장 많이 실패 https://ar5iv.labs.arxiv.org/html/2011.09792 |

### 1-1. 스피커 (담당: 송우주 — 설치와 설계 전부, 11/16 팀장 결정)

로봇이 말로 안내하는 부분 전체를 송우주가 맡는다: 스피커를 LIMO에 다는 것, 소리를 내는 프로그램, 무슨 말을 언제 할지.

- **BT와 맞출 것은 토픽 하나다.** BT가 `/ts/say` (std_msgs/String)로 말할 문장을 보낸다. 스피커 쪽은 이 토픽을 받아 소리로 낸다. 지금 BT가 보내는 것은 도움 요청 문장뿐이다 (예: "1번 테이블 2번 자리에 숟가락을(를) 놓지 못했습니다. 숟가락을(를) 직접 놓아 주세요.").
- **정해야 하는 것 (송우주):** 글을 소리로 바꾸는 방법 (설계 문서의 후보는 로봇에서 인터넷 없이 도는 espeak·Piper), 스피커와 USB 사운드카드를 LIMO 어디에 달지, 소리 크기, 문장이 겹칠 때 처리 (기다렸다 말하기 / 끊고 새로 말하기), 말할 문장 목록 (주문 확인, 세팅 시작, 세팅 완료, 사람이 가까이 있을 때, 도움 요청).
- **BT 쪽에서 추가로 보낼 문장** (주문 확인, 시작, 완료 등)은 문장 목록이 정해지면 권혁신이 BT에 넣는다.
- **주의:** LIMO 안의 `wego_ws`는 고치지 않는다. 우리 코드는 `table_setting_ws/` 아래에 둔다. 실물 로봇은 팀장이 있을 때만 움직인다.
- **근거:** 서빙로봇도 도착·오류를 소리로 알린다 https://academy.pudutech.com/en/docs/bei-la-cao-zuo-zhi-nan , 사람 가까이에서는 소리가 필요하다는 현장 의견 https://fpciw.org/wp-content/uploads/sites/15/2022/09/Bear-Robotics-White-Paper-FINAL.pdf

## 2. 모방학습 (집기)

| # | 적용할 것 | 상태 | 어디에 | 근거 |
|---|---|---|---|---|
| L1 | 쥐는 세기 통일: 닫을 때는 항상 끝까지 (명령 −0.14) | ✅ 결정·공지 / 🔧 학습 비교 중 | ADR-9 13번, `arm_provisional.yaml` | 그리퍼 두 값 처리 https://ar5iv.labs.arxiv.org/html/2311.16098 |
| L2 | 이동 자세는 정해진 동작으로 (11/13 시범 중간값), 모델은 다가가 쥐고 드는 데까지. 넘김 조건 뒤 집기 서버가 정해진 경로로 이동 자세를 만들고 쥠을 확인한 뒤 PickObject 성공 (11/16 통일). 녹화는 이동 자세까지 한 번에, 학습은 넘김 지점에서 잘라 쓴다 | ✅ 결정 / ⬜ 실물 확인 / ⬜ 잘라 낸 학습 비교 예정 (지금은 시범 전체로 학습) | ADR-9 14번, `arm_provisional.yaml` `handover`·`carry_path` | 모델 + 정해진 동작 https://arxiv.org/html/2506.18825v1 |
| L3 | 시험 방법 고정: 물건당 20회, 단계별 채점, 성공 기준, 실패 종류 기록 | 🔧 초안 있음 (PPO 작업 폴더 `docs/design/imitation_test_protocol.md`) / ❓ 숫자 확인 (40초, 2초, 2 cm·3°) | PR 예정 | https://arxiv.org/abs/2409.09491 |
| L4 | 시범 규칙: 같은 시작 자세, 1초 안에 출발, 멈춤 없이 한 번에, 쥐면 바로 들기, 10~15초, 사람이 화면에 안 나오게, 녹화에 물건 이름 | ⬜ 공지 필요 | Discord 공지, `ts_imitation` README | https://huggingface.co/docs/lerobot/il_robots |
| L5 | 느리거나 다시 잡은 시범 빼기 (움직인 시간이 중앙값의 1.5배 초과 또는 멈춤 합 5초 초과) | 🔧 도구 있음, 비교 학습 중 | PPO 작업 폴더 | https://www.figure.ai/news/helix-logistics |
| L6 | 더 오래 학습하고 중간 저장 모델 중에서 고르기, 예측 길이(chunk) 비교 | 🔧 비교 학습 중 (8만 스텝) | PPO 세션 | https://docs.google.com/document/d/1FVIZfoALXg_ZkYKaYVh-qOlaXveq5CtvJHXkY25eYhs |
| L7 | 평가 기준선에 "직전 명령 반복" 넣기, 닫는 시점 차이와 집는 구간 오차 보기 | 🔧 | PPO 세션 | 11/16 독립 검증 결과 |
| L8 | LIMO 정차 오차만큼 일부러 어긋나게 세워서 시범 찍기 (자리당 10개) | ❓ ADR-9 11번("매번 2~3 cm")과 문구 충돌 | ADR-9 | 3.1 cm 어긋남에 성공률 절반 https://arxiv.org/html/2505.23692v2 |
| L9 | Nav2 + 테이프 맞추기 뒤 정차 오차를 직접 재기 | ⬜ | 실물 | 공개 수치를 찾지 못함 |
| L10 | 교정 시범: 자주 실패하는 자세에 팔을 놓고 거기서부터 시범을 찍어 합쳐 재학습 | ⬜ (L3 실물 시험 뒤) | PPO 세션 | https://huggingface.co/docs/lerobot/hil_data_collection , https://arxiv.org/abs/2509.07953 |
| L11 | 컵·젓가락은 물건 쪽을 쉽게 (받침·고정 틀) | ❓ 50개 찍기 전에 정해야 함 | 식기함 | https://arxiv.org/abs/2302.13328 |
| L12 | 모방학습 위 강화학습: HIL-SERL을 컵 하나로. 시뮬에서 학습 과정을 먼저 돌려 본다 | ❓ 시뮬 1·2단계 시작 여부 | PPO 세션 | https://arxiv.org/html/2410.21845v3 , https://huggingface.co/docs/lerobot/hilserl |

## 3. 발표에서 근거로 쓸 수 있는 것

- 시판 서빙로봇은 식탁 앞까지만 나르고 식탁 위에 올리는 일은 사람이 한다. https://thespoon.tech/smile-robotics-makes-an-autonomous-table-bussing-robot
- Bear Robotics 시범 운영에서 직원들이 식탁 정리 기능을 요청했다. https://fpciw.org/wp-content/uploads/sites/15/2022/09/Bear-Robotics-White-Paper-FINAL.pdf
- 연구용 로봇 PR2는 물건 5개로 1인 상을 차리는 데 평균 2726초가 걸렸고, 실패 140번을 재시도로 복구했다. https://ar5iv.labs.arxiv.org/html/2011.09792
- 식료품점 로봇의 현장 과제 성공률은 35.7%였고, 단계별 신뢰도가 곱해지기 때문이라고 설명한다. https://ar5iv.labs.arxiv.org/html/2401.01474
- 우리 경우: 2자리 × 물건 4개 × 4단계 = 32단계. 단계당 95%면 전체 약 19%, 99%면 약 72% (직접 계산).
