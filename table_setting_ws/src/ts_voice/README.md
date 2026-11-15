# ts_voice

BT가 보내는 `std_msgs/msg/String` `/ts/say`를 LIMO에서 오프라인 한국어 음성으로 출력한다. 소리는 도착한 순서대로 한 문장씩 재생한다. 입력이 10문장 쌓이면 새 문장을 버리고 경고한다. 200자를 넘거나 빈 문장도 버린다.

## 설치와 실행 (LIMO의 ROS 2 Humble 호스트)

```bash
sudo apt install espeak-ng alsa-utils
espeak-ng --voices | grep ' ko '
aplay -l                         # USB 사운드카드 확인
amixer -c <카드번호> sset Master 50%  # 실제 믹서 이름은 amixer -c <번호> scontrols로 확인
cd ~/table_setting_ws
colcon build --packages-select ts_voice
source install/setup.bash
ros2 run ts_voice say_node --ros-args -p alsa_device:=default
```

다른 터미널에서 `source install/setup.bash` 후:

```bash
ros2 topic pub --once /ts/say std_msgs/msg/String "{data: '1번 테이블 두 자리 세팅을 시작합니다.'}"
```

`alsa_device`는 필요하면 `plughw:<카드번호>,<장치번호>`로 바꾼다. `voice` 기본값은 `ko`, `speed`는 145단어/분, `queue_size`는 10이다. `espeak-ng`와 `aplay`가 없으면 노드가 즉시 오류를 낸다. 음량은 USB 카드의 ALSA 믹서로 조절한다. `wego_ws`는 수정하지 않는다.

실물 발음·음량·USB 장치명과 BT 연동은 LIMO에서 확인해야 한다. 설치 위치와 판정 절차는 [`docs/design/speaker.md`](../../../docs/design/speaker.md)에 있다.
