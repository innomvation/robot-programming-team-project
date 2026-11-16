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
| [CLAUDE.md](CLAUDE.md) | 팀·AI 공용 요약: 확정 결정, 환경, 규칙, AI 작업 순서 |
| [AGENTS.md](AGENTS.md) | Codex 등 다른 AI용 입구 (CLAUDE.md를 따르라는 안내 + Git 규칙 요약) |
| [docs/design/overview.md](docs/design/overview.md) | 시나리오, 시스템 구조, 기술 스택, 일정 |
| [docs/design/evaluation.md](docs/design/evaluation.md) | 교수님 평가 기준 요약 |
| [docs/adr/README.md](docs/adr/README.md) | 설계 결정 기록 (ADR-1~8) |
| [docs/setup/real_measurements.md](docs/setup/real_measurements.md) | 실물 환경 측정표 (시뮬과 실물 치수 맞추기) |
| [docs/status/](docs/status/) | 날짜별 진행 기록 |
| [docs/setup/sim_code_on_real_limo.md](docs/setup/sim_code_on_real_limo.md) | 시뮬 코드로 실물 LIMO(바퀴·팔·그리퍼) 움직이기, 따라 하기 |
| [docs/setup/aruco_align.md](docs/setup/aruco_align.md) | 식기함 앞 자리를 ArUco 마커로 맞추기 (1단계: 가르치기 + 오차 재기) |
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

## 시뮬 설치 (Webots LIMO + OMX-F, 처음 한 번)
`table_setting_ws/src/ts_webots_sim`을 돌리기 위한 설치 순서. **권혁신 데스크탑(Ubuntu 24.04 + ROS 2 Jazzy)에서 쓴 방법 그대로**이고, 다른 PC에서 처음부터 따라 해 본 적은 아직 없다. 막히면 이 절을 PR로 고친다.

**1. Webots R2025a**: [cyberbotics 릴리스](https://github.com/cyberbotics/webots/releases/tag/R2025a)에서 `webots_2025a_amd64.deb`를 받아 설치한다 (`/usr/local/webots`에 깔린다).
```bash
sudo apt install ./webots_2025a_amd64.deb
```

**2. ROS 패키지**
```bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rqt-image-view python3-numpy
```

**3. webots_ros2 (교수님 저장소, 소스 빌드)**: 수업 자료와 같은 방법. 시뮬에 안 쓰는 로봇 패키지는 지우고 빌드한다.
```bash
mkdir -p ~/webots_ros2_ws/src && cd ~/webots_ros2_ws/src
git clone https://github.com/inmo-jang/webots_ros2.git
cd webots_ros2
rm -r webots_ros2_importer webots_ros2_epuck webots_ros2_tesla webots_ros2_mavic \
      webots_ros2_universal_robot webots_ros2_crazyflie webots_ros2_tiago webots_ros2_husarion
# 컨트롤러 연결 대기 1초 → 15초 (데스크탑에서는 1초면 가끔 실패했다)
git apply ~/robot-programming-team-project/table_setting_ws/patches/webots_ros2_driver-wait-15s.patch
source /opt/ros/jazzy/setup.bash
cd ~/webots_ros2_ws && rosdep install -i --from-path src --rosdistro jazzy -y && colcon build
```

**4. webots_ros2_limo (Jazzy 패치 적용)**: 자세한 설명은 [table_setting_ws/patches/README.md](table_setting_ws/patches/README.md).
```bash
mkdir -p ~/limo_ws/src && cd ~/limo_ws/src
git clone https://github.com/inmo-jang/webots_ros2_limo.git
cd webots_ros2_limo
git switch -c jazzy 68d4fc0
git am ~/robot-programming-team-project/table_setting_ws/patches/webots_ros2_limo-jazzy.patch
source ~/webots_ros2_ws/install/setup.bash
cd ~/limo_ws && colcon build --packages-select webots_ros2_limo
```

**5. 실행 확인**: 처음 실행할 때는 LIMO 3D 모델을 내려받으므로 인터넷이 필요하다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/webots_ros2_ws/install/setup.bash
source ~/limo_ws/install/setup.bash
cd ~/robot-programming-team-project
ros2 launch table_setting_ws/src/ts_webots_sim/launch/test_launch.py
# 다른 터미널(위 source 3줄 후): 4개가 active면 성공
ros2 control list_controllers
```
`joint_state_broadcaster`, `diffdrive_controller`, `arm_controller`, `gripper_controller`가 모두 `active`면 된다. 집기·2자리 세팅 같은 실험 스크립트는 [ts_webots_sim/README.md](table_setting_ws/src/ts_webots_sim/README.md)에 있다.
