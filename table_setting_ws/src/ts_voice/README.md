# ts_voice — BT 음성 안내

> **11/24 LIMO 실제 청취 확인:** `paplay`와 `alsa_card_name:=''`, `alsa_device:=pulse`로 실행한 `ts_voice_pulse_test`에서 `/ts/say` 시작 안내가 들렸다. 카드 이름 직접 ALSA 경로는 해당 현장에서 무음이었다. 아래의 이전 카드 검색 안내보다 **`run_voice.sh limo`의 Pulse 설정을 우선**한다. 로그인한 `wego` 사용자로 실행하며 sudo로 음성 노드를 켜지 않는다. LIMO 기본 통신은 도메인 53/Fast DDS이며 기존 환경변수는 보존한다. 현재 시스템 기본 출력이 스피커로 선택되어 있어야 한다. 이는 단일 토픽 발행 시험이며 실제 BT 전체 흐름 검증은 아직 아니다.

> 11/23 추가 리뷰: 생성 대상이 **94개**로 늘었다. 기존 38개 WAV는 새 진행 안내·조각을 포함하지 않으므로 재생성 후 배포해야 한다. BT 진행 안내 연결과 리뷰 4~6은 아직 미완료다. [현재 반영 범위](../../../docs/status/2026-11-23-speaker-review.md)를 먼저 확인한다.

실행 시 `--ros-args -p bt_config:=/실제/BT/config.yaml`을 추가하면 그 설정 문장과 생성 목록을 대조해 누락을 경고한다. 조각 재생은 전체 문장을 구성할 수 있는 경우에만 사용하며, 임의의 고장 이유까지 항상 읽을 수 있다는 뜻은 아니다.

## 바로 실행 (11/23)

패키지와 WAV를 복사하고 빌드한 환경에서는 아래 명령으로 음성 노드만 시작한다. 파일 누락·지원 USB 출력 누락·기존 `say_node` 실행 여부를 확인하며, 기존 프로세스는 종료하지 않는다. BT가 실행되는 터미널과 `ROS_DOMAIN_ID`를 같게 지정한다.

```bash
cd ~/table_setting_ws/src/ts_voice
bash scripts/run_voice.sh limo
```

노트북에서 시험할 때는 `TS_VOICE_DIR=~/ts_voice_wav bash scripts/run_voice.sh pc`를 사용한다. 노트북 소리는 PulseAudio 기본 출력으로 나간다. 실행 후 별도 터미널에서 `/ts/say`에 문장을 보내면 된다. 실행기 자체는 BT나 로봇 움직임을 시작하지 않는다. LIMO의 `apt`·`dpkg`와 `wego_ws`를 변경하지 않는다.

BT의 `/ts/say` (`std_msgs/msg/String`) 문장을 LIMO에서 읽는다. 고정 문장은 데스크탑에서 Supertonic 3 한국어 WAV로 만들고 LIMO에서 바로 재생한다. 목록에 없는 도움 요청은 LIMO의 eSpeak NG로 합성한다. `wego_ws`는 수정하지 않는다.

## 1. 데스크탑에서 음성 파일 만들기

Python 3.10 이상 환경에 `sherpa-onnx`와 `PyYAML`을 설치한다. 공식 [Supertonic 3 모델](https://github.com/k2-fsa/sherpa-onnx/releases/tag/tts-models)을 별도 폴더에 풀어 둔다. 모델·생성 WAV는 Git에 넣지 않는다. 생성기 API는 [공식 Python 예제](https://github.com/k2-fsa/sherpa-onnx/blob/master/python-api-examples/supertonic-tts.py)를 따른다.

```bash
python3 -m venv ~/ts_voice_venv
~/ts_voice_venv/bin/pip install sherpa-onnx PyYAML
# 모델 압축 파일을 받은 뒤 ~/models/sherpa-onnx-supertonic-3-tts-int8-2026-05-11/에 압축 해제
cd ~/robot-programming-team-project/table_setting_ws/src/ts_voice
~/ts_voice_venv/bin/python scripts/generate_voice.py \
  --model-dir ~/models/sherpa-onnx-supertonic-3-tts-int8-2026-05-11 \
  --bt-config ../ts_task_manager/scenarios/table_setting/config.yaml \
  --output ~/ts_voice_wav --num-steps 8
```

PR #45가 아직 로컬에 없으면 `--bt-config`를 생략할 수 있다. 이 경우 현재 BT의 고정 문장과 같은 기본값을 사용한다. **BT `speech` 문장을 바꾸거나 인원 범위가 달라지면 다시 생성**한다. `--dry-run`으로 모델 없이 문장 목록을 미리 본다. `--num-steps 2` 파일을 별도 출력 폴더에 만들어 8과 청취 비교할 수 있다. 문장 목록 밖의 중단 이유·여러 자리 도움 요청은 LIMO에서 동적으로 읽는다.

## 2. LIMO에 복사하고 실행하기

LIMO의 ROS 2 Humble 호스트에 USB 오디오 카드·스피커를 연결한다. `espeak-ng`는 **가변 도움 요청을 정확히 읽기 위해 필요**하다. 현재 LIMO에는 설치되어 있지 않으므로 목록 밖 문장은 기본 안내로 대체된다. 시스템 패키지 상태가 불안정하므로 LIMO에서 `apt`·`dpkg`를 실행하지 않는다. 팔 드라이버·텔레오퍼레이션·기존 프로세스와 컨테이너도 재시작하지 않는다.

데스크탑에서 먼저 **이 패키지 코드와 음성 파일 전체**를 복사한다. 아래 주소는 11/18에 SSH로 확인한 와이파이 주소이므로 연결이 바뀌면 다시 확인한다. 비밀번호나 토큰을 명령에 적지 않는다. `ts_voice`가 LIMO에 이미 있다면 덮어쓰기 전에 파일과 작업 상태를 확인한다.

```bash
LIMO_HOST=172.20.10.2  # 현재 와이파이에서 확인된 주소; 연결이 바뀌면 다시 확인
ssh "wego@$LIMO_HOST" 'mkdir -p /home/wego/table_setting_ws/src /home/wego/.local/share'
scp -r /home/songwoojoo/robot-project-review-20261104/table_setting_ws/src/ts_voice "wego@$LIMO_HOST:/home/wego/table_setting_ws/src/"
scp -r /home/songwoojoo/ts_voice_wav "wego@$LIMO_HOST:/home/wego/.local/share/ts_voice"
```

LIMO에서 `ls /home/wego/table_setting_ws/src/ts_voice/package.xml`과 `ls /home/wego/.local/share/ts_voice/manifest.json`으로 두 종류의 파일이 도착했는지 확인한다. USB 카드·스피커를 연결하고 다음을 실행한다.

```bash
aplay -l
cat /proc/asound/cards  # USB 오디오가 두 개다: "USB PnP Audio Device"(JMTek)와 스피커가 꽂힌 "GeneralPlus USB Audio Device"
AUDIO_CARD=$(grep -B1 GeneralPlus /proc/asound/cards | head -1 | awk '{print $1}')  # 카드 번호는 연결 순서마다 바뀐다
amixer -c "$AUDIO_CARD" scontrols
aplay -D "plughw:$AUDIO_CARD,0" /home/wego/.local/share/ts_voice/434abf0cd9e09606cd03.wav  # "안내 내용을 확인해 주세요"
cd ~/table_setting_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ts_voice
source install/setup.bash
ros2 run ts_voice say_node --ros-args -p voice_dir:=/home/wego/.local/share/ts_voice
```

**실행 순서:** LIMO의 `ts_voice`를 먼저 켠다 → 데스크탑 BT와 LIMO의 `ROS_DOMAIN_ID`가 같은지 확인한다 → 데스크탑에서 `ros2 topic info /ts/say -v`로 구독자가 보이는지 확인한다 → BT를 켠다. 늦게 켜진 구독자는 앞선 안내를 다시 받을 수 없다. 노드는 `/proc/asound/cards`에서 `alsa_card_name`(기본 `GeneralPlus,USB PnP Audio Device` — 쉼표로 여러 개)이 들어간 카드를 모두 찾아 각 `plughw:<번호>,0`에 **동시에** 재생하고, 시작 로그에 출력 장치를 남긴다 (11/18 리드: 스피커 두 대에서 동시에 들림 확인). 카드 번호는 USB 연결 순서에 따라 바뀌므로 번호를 고정하지 않는다. 다른 스피커를 쓰면 `-p alsa_card_name:=<카드 이름 일부>`로 바꾸고, 이름으로 찾지 않으려면 `-p alsa_card_name:="" -p alsa_device:=plughw:<카드>,<장치>`를 준다. 11/18 점검에서 `USB PnP Audio Device`(카드 0)로 재생하면 소리가 나지 않았고, `GeneralPlus`로 재생한 소리만 마이크에 잡혔다. ALSA 기본 장치(`default`)는 `/etc/asound.conf`에서 Jetson 내부 APE로 잡혀 있어 스피커로 나가지 않는다.

`aplay -l`에서 장치 번호가 0이 아니면 위 `plughw:$AUDIO_CARD,0`의 마지막 숫자도 바꾼다. 믹서가 있다면 `amixer -c "$AUDIO_CARD" scontrols`에 나온 이름으로 출력 50%에서 시작한다. 믹서 항목이 없다면 스피커 본체의 음량 조절부를 사용한다. 실제로 들은 뒤 1 m·3 m에서 알아들을 수 있는 가장 낮은 음량을 기록한다.

BT의 안내 문구는 송우주가 관리한다. PR #45의 `speech` 주문 확인·시작·완료·사람 접근 문구와 `ReportDone` 도움 요청 틀을 11/18에 확인했고 현재는 그대로 사용한다. `{people}`은 주문 자리 수(현재 한 사람당 한 자리)다. 문구가 바뀌면 `--bt-config`를 지정해 WAV를 다시 만들고 LIMO에 다시 복사한다.

## 3. 시험

노트북의 3.5 mm 스피커를 사용할 때는 USB 카드 자동 검색을 끄고 PulseAudio 출력으로 실행한다. 빈 문자열은 YAML 문자열로 전달해야 하므로 아래 따옴표를 유지한다.

```bash
source /opt/ros/humble/setup.bash
source ~/robot-project-review-20261104/table_setting_ws/install/setup.bash
ROS_DOMAIN_ID=223 ros2 run ts_voice say_node --ros-args \
  -p voice_dir:=/home/songwoojoo/ts_voice_wav \
  -p "alsa_card_name:=''" -p alsa_device:=pulse
```

발행 터미널에서도 `ROS_DOMAIN_ID=223`을 지정한다. 이 값은 노트북 시험용이며 팀 BT 연결 때는 양쪽 도메인을 맞춘다. 11/18 노트북에서 시작·주문 확인·단일 컵 도움 요청·완료 문장을 `/ts/say`로 발행했고 송우주가 실제 청취를 확인했다. BT가 실제 상황을 판단해 자동으로 발행하는 통합 시험은 별도다.

```bash
python3 scripts/test_voice.py
ros2 topic pub --once /ts/say std_msgs/msg/String "{data: '1번 테이블 세팅을 시작합니다.'}"
ros2 topic pub --once /ts/say std_msgs/msg/String "{data: '1번 테이블 1번 자리에 컵을 놓지 못했습니다. 컵을 직접 놓아 주세요.'}"
```

시험 스크립트는 문장 정규화·목록·긴급 안내 우선순위를 확인한다. **실물 발음·음량·스피커 장착·BT 연동은 별도로 확인해야 한다.** 위치와 판정 절차는 [`docs/design/speaker.md`](../../../docs/design/speaker.md)에 있다.
