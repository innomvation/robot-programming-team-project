# LIMO 리모컨 앱 (안드로이드)

휴대폰·갤럭시 탭에서 LIMO 에 **주문을 보내고, 비상 정지를 누르고, 진행 상태를 보는** 앱이다.
LIMO 와 같은 와이파이에 붙어 있으면 LIMO 의 rosbridge(ROS 토픽을 웹소켓으로 열어 주는 프로그램)에 직접 연결한다.

## 화면 (1차)
| 부분 | 하는 일 |
|---|---|
| 맨 위 연결 줄 | 초록=연결됨, 노랑=연결 중, 빨강=끊김. 끊기면 1·2·4·5초 간격으로 저절로 다시 붙는다 |
| 주문 | 테이블 1~3, 인원 1~2 고르기 → "보내기" → 확인 창에서 한 번 더 확인 → `/ts/order` 로 보냄 |
| 진행 상태 | `/ts/demo/status` 를 받아 지금 상태·단계·물건·결과를 보여 줌. 진행 중인데 5초 넘게 안 오면 빨간 글씨 |
| 음성 안내 | `/ts/say` 로 LIMO 가 말한 문장을 시간과 함께 최근 30개 |
| 비상 정지 | 화면 맨 아래에 항상 보이는 큰 빨간 버튼. **확인 창 없이** 바로 `/ts/demo/stop` 을 0.1초 간격으로 3번 보냄 |
| 연결 설정 | LIMO IP·포트를 넣고 저장. 다음에 앱을 열면 저장된 주소로 바로 연결 |

시연 중 화면이 꺼지면 비상 정지 버튼이 사라지므로, 앱이 켜져 있는 동안은 화면이 꺼지지 않게 했다.
끊겨 있을 때 비상 정지를 누르면 "못 보냄 — LIMO 를 직접 멈추세요" 가 빨갛게 뜬다 (앱이 멈췄다고 믿게 하지 않기 위해).

## 토픽 약속
| 토픽 | 타입 | 방향 | 상태 |
|---|---|---|---|
| `/ts/order` | std_msgs/String `"1번 테이블 2명"` | 앱 → LIMO | 시뮬 `scenario_runner.py`(SCEN_WAIT_ORDER)·BT `order.py` 와 같은 형식. **실물 실행기 `demo_runner.py` 는 아직 이 토픽을 안 받는다** (확인 필요: 실행기에 주문 받기를 붙일지) |
| `/ts/demo/stop` | std_msgs/Empty | 앱 → LIMO | `demo_runner.py` 가 이미 받는다 (받으면 바퀴 멈춤·`/ts/arm/stop`) |
| `/ts/demo/status` | std_msgs/String (JSON) | LIMO → 앱 | **제안.** 지금 실행기에는 없다. 아래 형식으로 1초마다 보내 주면 앱이 그대로 보여 준다 |
| `/ts/say` | std_msgs/String | LIMO → 앱 | 실행기가 이미 보낸다 (음성으로 말한 문장) |

`/ts/demo/status` 제안 형식 (모르는 칸은 빈 문자열):
```json
{"state": "running", "step": "pick", "item": "cup", "result": "", "message": "컵 집는 중"}
```
- `state`: idle(대기) · running(진행 중) · done(완료) · failed(실패) · stopped(정지됨)
- `step`: holder · pick · table · place · home (실행기 `--steps` 이름과 같음)
- `item`: plate · cup · spoon · chopsticks, `result`: ok · fail
- JSON 이 아닌 글자를 보내도 앱은 그 글자를 그대로 보여 준다.

## LIMO 쪽: 앱 전용 rosbridge (포트 9093)
지금 LIMO 의 rosbridge 9091 은 모든 토픽이 열려 있고, 9092 는 팔 MCP 전용이다. 앱은 둘 다 쓰지 않고 **앱 전용 9093** 에만 붙는다.
```bash
ros2 launch app/limo_remote/limo/rosbridge_app.launch.py          # port:=9094 처럼 바꿀 수 있음
```
- 앱이 보낼 수 있는 것: `/ts/order`, `/ts/demo/stop` / 받을 수 있는 것: `/ts/demo/status`, `/ts/say`. 나머지 토픽·서비스·액션은 모두 막힌다.
- 데스크탑(Jazzy rosbridge)에서 확인: `/cmd_vel`·`/ts/arm/stop` 보내기, `/ts/order` 엿듣기, `/ts/say` 거짓 보내기, 서비스 호출이 모두 "No match found … cancelling" 으로 막혔다.
- 주의 1: rosbridge 는 비밀번호가 없다. 같은 와이파이의 누구나 9093 으로 주문·정지는 보낼 수 있다. 그래서 바퀴·팔은 열지 않고, 앱에서 주문은 한 번 더 확인받는다.
- 주의 2: Humble rosbridge(지금 LIMO 호스트)는 보내기·받기를 따로 막지 못해 네 토픽이 양방향으로 열린다(네 개 밖은 막힘). Jazzy 포팅(`feature/limo-jazzy-port`) 뒤 컨테이너에서 띄우면 따로 막힌다.
- 주의 3: 서비스 막기를 빈 목록 `'[]'` 로 두면 데스크탑 Jazzy 에서 서비스 호출이 통과했다. 그래서 아무것과도 안 맞는 이름 하나만 허용하는 방식으로 막았다.
- 포트·주소는 앱의 "연결 설정"에서 바꿀 수 있어서, rosbridge 위치가 컨테이너로 바뀌어도 앱을 다시 만들 필요가 없다.

## 빌드
데스크탑에 Android SDK(`~/Android/sdk`, 플랫폼 35·빌드 도구 35)와 JDK 21 이 있어야 한다.
```bash
cd app/limo_remote
echo "sdk.dir=$HOME/Android/sdk" > local.properties     # 처음 한 번
./gradlew assembleRelease                                # → app/build/outputs/apk/release/app-release.apk (약 7 MB)
./gradlew testDebugUnitTest                              # 주문 문장·상태 읽기 시험 5개
```
팀 안에서만 쓰는 앱이라 release 도 디버그 키로 서명했다 (스토어에 올리지 않음).

## LIMO 없이 시험
```bash
bash app/limo_remote/limo/run_desktop_test.sh test   # rosbridge 9093 + 가짜 LIMO 띄우고 Kotlin 연결 시험
bash app/limo_remote/limo/run_desktop_test.sh        # 띄워만 둠: 휴대폰 앱에 데스크탑 IP 와 9093 을 넣어 눈으로 시험
```
- 가짜 LIMO(`fake_limo.py`)는 주문을 받으면 "주문 받음: …" 을 말하고, 물건 4개 × 4단계를 1초씩 진행하는 상태를 보낸다. 정지를 받으면 바로 stopped.
- ROS 는 `ROS_DOMAIN_ID=88` + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 로 이 컴퓨터 안에서만 돈다. 진짜 LIMO 에는 아무것도 가지 않는다.
- 연결 시험(`RosBridgeLiveTest`)이 확인하는 것: 주문이 가짜 LIMO 에 닿음 · 진행 중 상태를 받음 · 정지가 닿음 · 끊긴 뒤에는 보내기가 실패로 돌아옴 · 다시 연결됨.

## 휴대폰에 설치
같은 Tailscale 에 붙은 휴대폰에서 데스크탑이 잠깐 열어 둔 주소로 APK 를 받아 설치한다 (처음 한 번 "출처를 알 수 없는 앱 설치" 허용 필요).

## 남은 일
1. 실행기(`demo_runner.py`)에 `/ts/order` 받기와 `/ts/demo/status` 보내기 붙이기 — 실행기 담당과 정해야 함
2. LIMO 에 앱 전용 rosbridge 9093 띄우기 (Jazzy 포팅 뒤 컨테이너 안에서 권장) — 실물은 리드 입회 때
3. 갤럭시 탭 화면(가로)에서 배치 확인
