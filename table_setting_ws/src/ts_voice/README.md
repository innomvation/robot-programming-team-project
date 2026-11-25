# ts_voice — BT 음성 안내 (11/24)

BT가 보내는 `/ts/say`와 작업 진행 기록 `/ts/status`를 받아 스피커로 안내한다. LIMO에서는 **NoMachine으로 로그인한 wego 사용자의 PulseAudio 출력**을 기본 사용한다. 11/24 직접 ALSA 출력은 무음이었고 `paplay` 및 Pulse 음성 노드는 실제로 들렸다.

## 바로 실행

최신 소스와 95개 WAV를 설치한 작업 공간:

```bash
cd ~/table_setting_ws/src/ts_voice
bash scripts/run_voice.sh limo
```

기본 도메인은 53/Fast DDS다. 환경에 이미 지정된 값이 있으면 보존한다. 실제 BT와 동일하게 맞춘다. sudo로 실행하지 않는다. `ts_voice`를 BT보다 먼저 시작한다. 로봇 명령·wego_ws·시스템 패키지는 변경하지 않는다.

설치 없이 배포 묶음을 쓰는 경우 압축 해제 폴더의 `START_LIMO.sh`를 실행한다. 이 스크립트는 묶음의 소스와 WAV를 직접 사용하므로 기존 작업 공간을 덮어쓰지 않는다. 사용자가 오늘 켠 `ts_voice_pulse_test`는 해당 창에서 Ctrl+C로 종료한 뒤 실행한다. 다른 사람이 켠 프로세스의 교체는 담당자와 조율한다.

## 입력과 자동 안내

- `/ts/say` (`std_msgs/String`): 기존 문장 또는 아래 JSON 사건. 기본 안내는 PR #45가 주문 수락·완료·실패에 맞춰 발행한다.
- `/ts/status`: PR #45의 기존 상태 문자열을 읽어 가지러 이동·집기 성공·자리 이동·놓기 성공·재시도·복귀를 자동 안내한다. BT 변경 없이 사용할 수 있다. `progress_from_status:=false`로 끌 수 있으며 BT가 직접 진행 안내를 발행하도록 바뀌면 끈다. 상태 문자열 형식 변경 시 `Progress`와 시험을 함께 갱신한다.
- `/ts/demo/status`: 현재 현장의 `demo_runner` JSON 상태도 지원한다. 1초마다 반복되는 상태는 억제하고, 집는 중·놓는 중·명시적인 놓기 성공·이동·복귀를 안내한다. `table` 단계 진입만으로 집기 성공을 추측하지 않는다(현장 실행기는 최종 집기 결과 전 이동을 시작할 수 있음). `demo_progress_from_status:=false`로 끌 수 있다. 현장 추가 문구를 포함한 최신 생성 대상은 **109개**다.
- `/ts/say_urgent`: 문자열 문장을 우선순위 0으로 처리하고 현재 재생을 중단한다.
- JSON 종류: `person_near`(0), `help`(1), `order_ok/start/done`(2), `progress`(3). 기존 문자열은 사람 접근 문장 일치/도움 요청 표현으로 우선순위를 추정한다. **명시적 종류 또는 긴급 토픽이 권장 경로**다.

```json
{"key":"order_ok","args":{"table":1,"people":2}}
{"key":"help","args":{"text":"1번 테이블 1번 자리에 컵을 놓지 못했습니다. 컵을 직접 놓아 주세요."}}
```

`{people}`은 주문 자리 수다. 현재 한 사람당 한 자리이므로 "명" 문구를 유지한다. 사람 감지 `person_near_topic`은 **아직 연결 안 됨**. 음성 노드는 사람을 감지하거나 주행을 멈추지 않는다.

## 음성·대기열·오류 처리

고정 문장과 조각 95개는 데스크탑 Supertonic 3 한국어로 미리 생성한다. 전체 문장을 가진 WAV가 있으면 그대로, 없으면 **원문 전체를 표현할 수 있는 조각**을 순서대로 재생한다. 여러 자리·물건 도움 요청 3종을 시험했다. 임의 고장 이유까지 모두 읽을 수 있다는 뜻은 아니다.

조각으로 처리할 수 없는 문장은 eSpeak NG가 있으면 합성한다. 없으면 원문 오류 로그와 기본 안내를 낸다. LIMO에는 현재 eSpeak NG가 없으며 apt·dpkg 실행 금지다. 지원되지 않은 문장을 읽었다고 기록하지 않는다.

대기 순서는 사람 접근·명시적 긴급 → 도움 요청 → 일반 → 진행이다. 일반/진행은 10초 이상 밀리면 버리고, 연속 같은 문장은 10초 내 한 번만 처리한다. 같은 문장이 더 높은 긴급도로 오면 억제하지 않는다. 우선순위 0은 현재 aplay와 조각 재생·동적 합성을 중단한다. 실제 주행 안전 정지는 별도 제어가 맡는다.

manifest/WAV 일부가 없으면 경고 후 나머지를 재생한다. 목록 전체가 없고 동적 엔진도 없으면 노드는 살아 있지만 안내할 자원이 없어 오류 로그만 나올 수 있다. 운영 전 누락 경고를 해결한다.

## WAV 생성과 BT 문장 일치 확인

숫자를 영어처럼 읽지 않도록 생성 시에만 `1번 → 일 번`, `2번 → 이 번`, `3번 → 삼 번`, `1명 → 한 명`, `2명 → 두 명`으로 변환한다. 토픽 입력 문장·manifest 검색 키·파일 이름은 그대로 유지한다. 생성 뒤 `scripts/normalize_voice.py --input /원본/WAV --output /별도/음량조정/WAV`로 원본을 보존하며 평균 신호 크기를 맞출 수 있다. 음량 조정 스크립트는 재생하지 않는다.

노트북 전용 Python 환경에 `sherpa-onnx`, `PyYAML`을 설치하고 [공식 Supertonic 모델](https://github.com/k2-fsa/sherpa-onnx/releases/tag/tts-models)을 별도 폴더에 둔다. 생성 WAV·모델은 Git에 넣지 않는다.

```bash
python scripts/generate_voice.py --model-dir /path/to/model \
  --bt-config /path/to/BT/config.yaml --output /path/to/ts_voice_wav --num-steps 8
TS_VOICE_BT_CONFIG=/path/to/BT/config.yaml \
TS_VOICE_MANIFEST=/path/to/ts_voice_wav/manifest.json python3 scripts/test_voice.py
```

BT 문구를 바꾸면 재생성한다. 노드에 `-p bt_config:=/path/to/BT/config.yaml`을 주면 시작 시 그 설정의 누락 문장을 경고한다. 생략하면 기본 문구와 비교한다. `bt_config`를 읽을 때 PyYAML이 필요하다.

## 출력·시험

기본은 `alsa_device:=pulse`, `alsa_card_name:=''`다. 시스템 기본 출력이 실제 스피커로 선택되어 있어야 한다. 직접 ALSA가 필요한 별도 환경에서만 `alsa_card_name:=GeneralPlus,USB PnP Audio Device`로 이름을 검색해 여러 출력에 동시에 재생한다. 카드 검색은 시작 시 한 번이며 USB 번호를 고정하지 않는다. Pulse 기본 출력은 **두 스피커 동시 출력을 보장하지 않는다**.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=53 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic pub --once /ts/say std_msgs/msg/String "{data: '1번 테이블 세팅을 시작합니다.'}"
```

11개 단위 시험과 109개 실제 파일 목록 대조를 확인했다. 현장 Jazzy→Humble `/ts/say` 수신과 가짜 하드웨어를 쓰는 현장 실행기 전체 흐름의 실제 스피커 재생 로그를 확인했다. 이는 실제 로봇 주문 전체 흐름과 다르다. 최신 상태는 [11/25 연동 기록](../../../docs/status/2026-11-25-speaker-integration.md)을 따른다. 스피커 장착·두 출력·거리별 명료도 및 실제 팔/주행 주문은 아직 확인 전이다.
