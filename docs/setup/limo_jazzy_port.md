# LIMO 바퀴·센서를 Jazzy 컨테이너로 옮기기 (포팅 준비·배포 절차)

**결론:** LIMO 호스트(Ubuntu 22.04, ROS 2 Humble)에서 `ros2 launch wego teleop_launch.py viz:=true` 로 돌던 바퀴·센서 스택을
ROS 2 Jazzy 컨테이너 `limo_jazzy` 에서 돌릴 준비를 데스크탑에서 끝냈다. 필요한 패키지는 모두 Jazzy 에서 빌드되고(고친 곳 4군데),
가짜 하판(MCU)으로 `/odom` 50 Hz · `/imu` 100 Hz · `/odometry/filtered` 30 Hz · rosbridge 까지 확인했다.
라이다·카메라는 데스크탑에 실물이 없어 "켜지고 장치를 기다리는 것"까지만 봤다. LIMO 에서는 **원본 설정을 읽어 비교 → 이미지 빌드 → 호스트 launch 끄고 컨테이너 켜기 → 점검** 순서로 하고, 약 1시간 30분~2시간 30분 걸릴 것으로 본다.

- 지킬 것: LIMO **호스트에서 apt/dpkg 금지, `wego_ws` 수정 금지.** 설치·빌드는 모두 컨테이너(이미지) 안에서. 프로세스는 PID 로만 끈다.
- 되돌리기는 컨테이너를 끄고 호스트 launch 를 원래대로 켜면 끝이다 (호스트를 하나도 안 바꾸므로).
- 파일: 저장소 `limo_jazzy/` (ROS 패키지 `limo_jazzy_bringup`, `docker/`, `tools/`). `table_setting_ws` 밖에 둬서 팀 빌드·rosdep 에 영향이 없다.

## 1. 왜 하나
팔(OMX-F)은 이미 LIMO 위 Jazzy 컨테이너에서 돌고, 바퀴·센서는 호스트 Humble 에서 돈다. 그래서 둘 사이에서
- 공유 메모리로는 데이터가 안 넘어가고 UDP 로만 통한다 (`fastdds_udp.xml`, 11-02 확인),
- 호스트 센서는 `ROS_LOCALHOST_ONLY=1`, 팔은 도메인 0 이라 실행기가 rclpy 컨텍스트를 둘 만든다 (`limo_demo_runner.md` "ROS 연결"),
- TF 가 두 그래프로 갈라진다.

바퀴·센서도 Jazzy 로 옮기면 같은 배포판·같은 도메인 하나가 된다. 다만 **호스트에서 Humble 로 도는 우리 스크립트(실행기·음성 등)는 그대로 Humble** 이라 그쪽 섞임은 남는다 (8절 위험).

## 2. 패키지별 Jazzy 상태 (2026-11-18 조사)
| 패키지 (LIMO 판) | Jazzy 상태 | 이번에 쓰는 것 | 출처 |
|---|---|---|---|
| limo_base·limo_msgs·limo_description (0.0.1) | 공식 Jazzy 판 없음. 브랜치는 foxy·humble·humble-dev·master 뿐 | 소스 빌드 (humble `dcc5a86`) + 패치 2개 | [agilexrobotics/limo_ros2](https://github.com/agilexrobotics/limo_ros2) |
| ydlidar_ros2_driver (1.0.1) | 공식 Jazzy 판·apt 없음. 브랜치 humble·master 뿐 | 소스 빌드 (humble `4ef70d3`, src 는 1.0.1 과 같음) + 패치 2개 | [YDLIDAR/ydlidar_ros2_driver](https://github.com/YDLIDAR/ydlidar_ros2_driver) |
| YDLidar-SDK | ROS 무관 (CMake) | 소스 빌드 (master `e008f32`, SDK 1.2.20), 작업 공간 안에 설치 | [YDLIDAR/YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) |
| orbbec_camera (1.5.8) | apt `ros-jazzy-orbbec-camera` 2.10.7 이 있지만 **v2 라 OpenNI 장치(DaBai) 미지원**. v1(main 계열)은 README 에 Foxy·Humble·Jazzy 지원 | 소스 빌드 **v1.5.8 (LIMO 와 같은 판)**, 패치 없음. arm64 SDK 바이너리 포함 | [OrbbecSDK_ROS2 v2-main README](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/README.MD) ("For legacy OpenNI devices: use the main branch"), [v1.5.8 README](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v1.5.8/README.MD) |
| robot_localization (3.6.0) | apt 있음: `ros-jazzy-robot-localization` 3.8.4 (amd64·arm64) | apt | [index.ros.org](https://index.ros.org/p/robot_localization/), [arm64 Packages](http://packages.ros.org/ros2/ubuntu/dists/noble/main/binary-arm64/Packages.gz) |
| rosbridge_server | apt 있음: `ros-jazzy-rosbridge-server` 2.7.1 (amd64·arm64) | apt | [index.ros.org rosbridge_suite](https://index.ros.org/r/rosbridge_suite/), 같은 Packages |
| navigation2 (1.1.19 소스) | apt 있음: `ros-jazzy-navigation2` 1.3.14 (amd64·arm64) | teleop launch 에는 없음 → 이번엔 안 넣음 (필요하면 Dockerfile 에 한 줄) | 같은 Packages |
| robot_state_publisher·joint_state_publisher·xacro·tf2_ros | apt 있음 | apt | 같은 Packages |
| camera_info_manager·image_publisher (orbbec 의존) | apt 있음 | apt | 같은 Packages |
| wego (1.0.4, teleop_launch.py) | 공개 저장소 없음 (확인 필요) | **대신 `limo_jazzy_bringup.launch.py` 를 새로 씀** | — |

apt 판 확인: 데스크탑 `apt-cache policy ros-jazzy-…` (amd64) 와 위 arm64 `Packages.gz` 를 직접 읽음.

## 3. 데스크탑에서 한 것 (Ubuntu 24.04, Jazzy, x86)
작업 공간 `~/limo_jazzy_ws` (저장소 밖, 소스는 `limo_jazzy/docker/limo_jazzy.repos` 의 고정 커밋).
데스크탑에는 sudo 가 없어 apt 에 없는 3개(`camera_info_manager`, `image_publisher`, `camera_calibration_parsers`)와 rosbridge 를 `apt-get download` + `dpkg -x` 로 `~/limo_jazzy_ws/.deps` 에 풀어 썼다 (`deps_env.sh`). LIMO 컨테이너는 apt 로 깐다.

| 시험 | 결과 |
|---|---|
| 전체 빌드 (8 패키지, 깨끗한 상태, `-j8`) | 성공, 56 s. 컴파일 에러 0, rclcpp API 경고(deprecated) 0 (남은 경고는 unused·format 같은 원래 코드 경고) |
| 고정 커밋으로 새로 받아 패치 적용 → 빌드 (Dockerfile 과 같은 순서, `-j4`) | 성공, 42 s. 소스 받기 8 s (얕게 받기: limo_ros2 241 MB, Orbbec 91 MB) |
| Orbbec v1.5.22 (main 끝) 도 Jazzy 빌드 | 성공 (안 씀, LIMO 와 같은 v1.5.8 로 고정) |
| Orbbec arm64 바이너리 | `SDK/lib/arm64/libOrbbecSDK.so.1.10.8` AArch64, GLIBC ≤ 2.27·GLIBCXX 3.4.22 필요 (24.04 에서 충족). `libdepthengine` 은 `libEGL.so.1` 필요 → 이미지에 `libegl1` |
| limo_base + 가짜 MCU (`tools/fake_limo_mcu.py`, pty 로 LIMO 직렬 규약 흉내) | `/odom` 50.6 Hz (frame odom→base_link), `/imu` 101 Hz (imu_link), `/limo_status` 12.0 V, `/cmd_vel` 0.1/0.2 → 하판에 같은 값 전달 → odom 속도 0.1/0.2 |
| `limo_jazzy_bringup.launch.py` 전체 + 가짜 MCU | `/odometry/filtered` 30.4 Hz, TF 뿌리 1개(odom) — base_link·laser_link·imu_link·camera_link 모두 이어짐 |
| rosbridge (포트 바꿔 9191) | 웹소켓으로 `/odometry/filtered` 30개 받고, `/cmd_vel` publish → 가짜 바퀴 이동 확인 |
| 라이다 노드 (장치 없음) | 파라미터 읽기 정상, `/dev/ydlidar` 못 열어 종료 → launch 가 3 s 마다 다시 켬(respawn) |
| Orbbec 노드 (카메라 없음) | 라이브러리 로드·파라미터 정상, "No Device found, using usb event to trigger" 로 기다림 |
| 종료 (Ctrl+C) | 패치 뒤 limo_base 정상 종료 (코드 0) |

### 고친 것 (`limo_jazzy/docker/patches/`, 이미지 빌드 때 자동 적용)
| 파일 | 증상 | 고친 것 |
|---|---|---|
| limo_base `limo_base_node.cpp` | Ctrl+C 때 `context cannot be slept with because it's invalid` → SIGABRT(-6). **Jazzy `rclcpp::Rate` 는 ROS 시계로 자서 shutdown 뒤 sleep 이 예외** (Humble 은 std 시계) | spin 뒤 `rclcpp::Rate.sleep()` → `std::this_thread::sleep_for` |
| limo_base `limo_driver.cpp` | 소멸자가 직렬 읽기 스레드를 join 안 함 → 종료 때 `std::terminate` 가능 | 소멸자에서 join (스레드는 `rclcpp::ok()` false 면 끝남) |
| ydlidar_ros2_driver `package.xml` | colcon 이 SDK 보다 드라이버를 먼저 빌드 → `ydlidar_sdkConfig.cmake` 못 찾음 | `<build_depend>ydlidar_sdk</build_depend>` |
| ydlidar_ros2_driver `CMakeLists.txt` | SDK 를 `/usr/local` 대신 작업 공간에 설치하면 `YDLIDAR_SDK_LIBRARY_DIRS` 가 비어 `-lydlidar_sdk` 링크 실패 | 비어 있으면 설정 파일 위치에서 lib 경로 계산 |
| (빌드 제외) limo_car | `libgazebo_ros` 의존 (Gazebo Classic, Jazzy 에 없음) | 이미지에서 지움 (실물에 필요 없음) |

### LIMO URDF
`~/limo_viz/limo.urdf` (LIMO 호스트 robot_state_publisher 가 내던 것)는 공개 `limo_ros2` humble 의 `limo_four_diff.xacro` 와 **다르다**:
LIMO 판에는 `base_footprint`, `depth_camera_link`, gazebo 플러그인이 없다 → wego 가 고친 판으로 보인다. 그래서 launch 는 LIMO 판을 그대로 `limo_jazzy_bringup/urdf/limo_four_diff_wego.urdf` 로 쓴다 (메시 경로만 `package://limo_description/meshes`, 메시 파일은 공개판과 바이트까지 같음).

## 4. 새 launch: `limo_jazzy_bringup.launch.py`
호스트 실측(webots_ros2_limo `limo_sensors.py` 머리 주석, 2026-10-06 wego teleop_launch.py 에서 잼)과 같은 이름·토픽·frame 을 낸다.

| 노드 | 토픽 / frame | 값 출처 |
|---|---|---|
| `/limo/limo_base` | `/odom` (odom→base_link, TF 는 안 냄) · `/imu` (imu_link) · `/limo_status` · `/cmd_vel` 받음 | 소스 (토픽은 절대 이름) + 실측 |
| `/ydlidar_ros2_driver_node` | `/scan` laser_link, ±110°, 10 Hz | `config/ydlidar_limo.yaml` — **포트·baud·sample_rate·reversion/inverted 는 LIMO 에서 복사 필요** |
| `/camera/camera` (dabai.launch.py) | `/camera/color/image_raw`, `/camera/depth/image_raw` (색에 맞춤), `/camera/depth_registered/points` | 해상도·fps 는 실측값으로 넣음. **wego 가 쓰는 orbbec launch·인자 확인 필요** (DaBai DC1 은 README 표에 없고 udev 규칙에만 있음) |
| `/ekf_filter_node` | `/odometry/filtered` 30 Hz + odom→base_link | `config/ekf.yaml` = 표준값 + 30 Hz. **LIMO 에서 복사 필요** |
| `robot_state_publisher` + `joint_state_publisher` | base_link·laser_link·imu_link·바퀴 | LIMO URDF |
| 카메라 받침 정적 TF 3개 | base_link→camera_mount→camera_rotate→camera_link | 프레임 이름은 wego `camera_tilt_launch.py` 와 같음, **값은 시뮬 값 — 확인 필요** |
| `/rosbridge_websocket` | 포트 9091 | 호스트 본체 rosbridge 와 같은 포트 |
| (선택) `arm_tf:=true` | base_link→world (OMX-F URDF 뿌리) | 시뮬 armMount (0, 0, 0.06), 높이 추정 |

인자: `base_port`(기본 `ttyTHS1`, 확인 필요), `lidar/camera/ekf/rsp/camera_tf/rosbridge:=true|false`, `lidar_params`, `ekf_params`, `rosbridge_port`, `arm_tf`, `arm_x/y/z`.

## 5. LIMO 에서 할 일 (순서대로)
LIMO 접속: `tailscale ssh wego@100.74.196.60`. 바퀴를 **띄운 상태**(받침 위)에서 시작한다.

### 5-1. 원본 읽기 (호스트, 읽기만, 약 10분)
1. 평소처럼 호스트 teleop 을 켠다 (지금 방식 그대로):
   `source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && ros2 launch wego teleop_launch.py viz:=true`
2. 데스크탑에서 도구를 보낸다: `tar -C ~/rpt-limo-jazzy -czf - limo_jazzy | tailscale ssh wego@100.74.196.60 'tar -C ~ -xzf -'`
3. LIMO 에서: `bash ~/limo_jazzy/tools/capture_host_reference.sh` → `~/limo_jazzy/host_ref_<시각>/`
   (시스템·팔 컨테이너 설정·장치 이름·udev 규칙·wego launch/설정 파일·각 저장소 git diff·노드 목록·파라미터 덤프·토픽 주기·TF 그림)
4. 데스크탑으로 가져오기: `tailscale ssh wego@100.74.196.60 'tar -C ~/limo_jazzy -czf - host_ref_<시각>' | tar -C ~/limo_jazzy_ws -xzf -`

### 5-2. 설정 맞추기 (데스크탑, 약 20~30분)
`host_ref` 를 보고 아래를 고쳐 이 브랜치에 커밋한다.
| 무엇 | 어디서 읽나 | 어디를 고치나 |
|---|---|---|
| 바퀴 직렬 포트 | `files/wego/launch/teleop_launch.py`·`params/_limo_limo_base.yaml` 의 `port_name`, `report.txt` 장치 목록 | `LIMO_BASE_DEV`, launch `base_port` 기본값 |
| 라이다 장치·설정 | `files/.../ydlidar*.yaml`, `params/_ydlidar_ros2_driver_node.yaml` | `config/ydlidar_limo.yaml` (frame_id 는 laser_link 유지) |
| EKF | `files/.../*ekf*.yaml`, `params/_ekf_filter_node.yaml` | `config/ekf.yaml` |
| 카메라 | teleop 이 include 하는 orbbec launch 와 인자, `params/_camera_camera.yaml`, `lsusb` 의 `2bc5:xxxx` | launch 의 dabai 인자 (필요하면 다른 launch 파일) |
| 카메라 받침 TF | `files/wego/launch/camera_tilt_launch.py` | launch `camera_tf` 값 |
| imu_link TF | `files/frames_*.pdf` — limo_base 가 base_link→imu_link (0,0,0) 를 정적 TF 로 내는데 URDF 는 (0,0,−0.1) | 호스트에서 어느 쪽이 이기는지 보고 같게 |
| 팔 컨테이너 RMW·도메인·IPC | `report.txt` "팔 컨테이너 설정" | `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `IPC_HOST` |
| wego 소스 차이 | `files/git_diff_*.patch`, `limo_base` 등 버전 | 차이가 있으면 patches 에 반영 |
| 디스크 | `report.txt` `df -h` | 이미지 약 3 GB 필요 (추정) |

### 5-3. 이미지 빌드 (LIMO, 컨테이너 안에서만 설치, 약 20~40분)
```bash
tar -C ~/rpt-limo-jazzy -czf - limo_jazzy | tailscale ssh wego@100.74.196.60 'tar -C ~ -xzf -'   # 고친 설정 다시 보내기 (데스크탑)
cd ~/limo_jazzy && bash docker/build_image.sh        # LIMO. 로그 ~/limo_jazzy/build_image.log
```
- `ros:jazzy-ros-base` (arm64) 받기 → apt (robot_localization·rosbridge 등) → 소스 고정 커밋 받기 → 패치 → `colcon build -j4`.
- 이 동안 호스트 teleop 은 계속 켜 둬도 된다 (장치를 안 씀).
- 받기가 느리면 `BASE=robotis/open-manipulator:5.1.4 bash docker/build_image.sh` (이미 있는 팔 이미지 바탕, 받기 없음 — 그 이미지 안의 패키지와 부딪히는지는 확인 필요).

### 5-4. 호스트 launch 끄고 컨테이너 켜기 (약 10분 + 문제 풀기 15~45분)
```bash
cd ~/limo_jazzy/docker
bash limo_jazzy.sh host-status        # 호스트에서 장치를 잡은 프로세스 목록
bash limo_jazzy.sh host-stop          # teleop_launch 를 PID 로 SIGINT (또는 그 터미널에서 Ctrl+C)
#   호스트 rosbridge 9091 을 따로 켰다면 그것도 PID 로 끈다 (같은 포트)
LIMO_BASE_DEV=/dev/<5-2 에서 정한 것> LIMO_LIDAR_DEV=/dev/<라이다> bash limo_jazzy.sh create
bash limo_jazzy.sh up                 # 컨테이너 안에서 launch (백그라운드, /tmp/bringup.pid)
bash limo_jazzy.sh log 80
bash limo_jazzy.sh check 15           # 아래 체크리스트 자동 점검
```
장치 넘기기 (`create` 가 하는 것):
- 바퀴 직렬: `--device <실제 장치>:<같은 이름>` (컨테이너 안 이름 = launch `base_port`).
- 라이다 USB 직렬: `--device <실제 장치>:/dev/ydlidar`. 호스트 udev 별칭(`/dev/ydlidar` 등)이 없으면 `/dev/serial/by-id/...` 를 준다. 컨테이너를 만들 때 실제 장치(`/dev/ttyUSB0` 등)로 고정되므로 **USB 를 다시 꽂아 번호가 바뀌면 `remove` → `create`**.
- 카메라 USB (Orbbec, libusb·LibUVC 방식): `-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' -v /run/udev:/run/udev:ro`. 컨테이너 안은 root 라 udev 권한 규칙은 필요 없다.
- udev 규칙: **호스트에 새로 깔지 않는다** (호스트 수정). 호스트에 이미 있는 규칙(wego 설치 때 들어간 것, 5-1 에서 목록 저장)과 별칭을 그대로 쓴다.
- 카메라가 안 잡히면: `bash limo_jazzy.sh remove && DEV_MODE=privileged bash limo_jazzy.sh create` (`--privileged -v /dev:/dev`, 모든 장치).
- 통신: `--network host`, 기본 `ROS_DOMAIN_ID=0`, `rmw_fastrtps_cpp`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (팔 드라이버가 11/16·11/18 실물에서 Fast DDS·도메인 0 이었음; 컨테이너끼리 공유 메모리 문제 피하기). 5-2 에서 다르면 바꾼다.

### 5-5. 확인 체크리스트
`limo_jazzy.sh check 15 --arm` 이 1~5 를 자동으로 PASS/FAIL 로 찍는다. 기준은 호스트 실측값.
1. `/scan`: 8~12 Hz, frame `laser_link`, 각도 −110°~+110°, 빔 248±3, 빈 빔 0.0. **그리고 눈으로**: 손을 로봇 앞·왼쪽에 대고 RViz(데스크탑 `~/limo_viz` 방식) 에서 같은 방향에 보이는지 (reversion/inverted 가 틀리면 거울상 → 장애물 정지가 엉뚱한 쪽을 봄).
2. `/odom` 40~60 Hz, `/imu` 80~120 Hz, `/odometry/filtered` 25~35 Hz (frame odom). 바퀴 띄운 채 `/cmd_vel` 0.05 m/s 를 1 s 만 → odom 이 늘었다 멈추는지.
3. 카메라: `/camera/color/image_raw`·`/camera/depth/image_raw` 20~35 Hz, frame `camera_color_optical_frame`, `/camera/depth_registered/points` 나옴, `camera_info` 의 fx≈490.9·cx≈317.5·cy≈217.4 (호스트 값).
4. TF 하나: 뿌리 프레임이 `odom` 하나, base_link·laser_link·imu_link·camera_link·camera_color_optical_frame 이 모두 이어짐.
5. 팔과 같은 그래프: 같은 도메인에서 `/joint_states` 에 joint1..5·gripper 가 보이고, `arm_tf:=true` 로 켰을 때 `link1`·`end_effector_link` 뿌리도 `odom`.
   (`bash limo_jazzy.sh up arm_tf:=true`; 팔 데몬 `arm_daemon.sh status` 의 `rmw`·`domain` 과 같아야 함)
6. rosbridge 9091: 데스크탑 `~/limo_viz/start.sh` (9091 중계) 로 RViz 에 scan·odom·카메라가 보이는지. 팔 rosbridge 9092 는 그대로.
7. 부하: `tegrastats` 또는 `top` 으로 CPU (UDP 로 카메라·점구름을 보내면 호스트 때보다 무거울 수 있음, 8절).
8. 끄고 켜기: `limo_jazzy.sh down` → 모든 노드가 15 s 안에 꺼지는지 → `up` 다시.

### 5-6. 되돌리기 (호스트 Humble 로, 약 5분)
```bash
bash ~/limo_jazzy/docker/limo_jazzy.sh down      # 컨테이너 안 노드 끄기 (장치 놓아 줌)
bash ~/limo_jazzy/docker/limo_jazzy.sh remove    # 컨테이너 지우기 (이미지는 남겨 다시 쓸 수 있음)
source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && ros2 launch wego teleop_launch.py viz:=true
```
호스트는 하나도 안 바꿨으므로 이것으로 원래 상태다. 이미지까지 지우려면 `docker image rm limo-jazzy:0.1` (+ `ros:jazzy-ros-base`).
컨테이너는 `--restart no` 라 LIMO 를 껐다 켜면 자동으로 안 켜진다 → 재부팅하면 호스트 방식으로 돌아간다 (자동 시작은 검증 뒤에 따로 정한다).

## 6. 걸리는 시간 (LIMO 를 켠 뒤 실제 작업)
| 단계 | 예상 | 근거 |
|---|---|---|
| 5-1 원본 읽기 | 10분 | 스크립트 1번 + 복사 |
| 5-2 설정 맞추기 | 20~30분 | 파일 5~6개 비교 |
| 5-3 이미지 빌드 | 20~40분 | 받기 약 0.7 GB (기본 이미지 ~0.25 GB, apt ~0.2 GB, 소스 0.35 GB) + 빌드: 데스크탑 `-j4` 42 s → Orin Nano 약 5~8분 (추정, 4~10배) |
| 5-4 켜기 + 문제 풀기 | 25~55분 | 장치 이름·카메라 USB 권한·라이다 방향이 처음엔 잘 안 맞을 수 있음 |
| 5-5 점검 | 15분 | |
| 5-6 되돌리기 시험 | 5분 | |
| **합계** | **약 1시간 30분 ~ 2시간 30분** | 와이파이가 느리면 5-3 이 더 걸림 |

## 7. 남은 "확인 필요"
- wego teleop_launch.py 의 실제 구성 (어떤 노드를 켜는지, `viz:=true` 가 무엇인지, 카메라 launch·인자, rosbridge 를 같이 켜는지).
- 바퀴 직렬 포트 이름 (`ttyTHS1` 추정), 라이다 모델·설정, EKF 설정, 카메라 받침 TF 값.
- 팔 컨테이너의 IPC 설정 (`ipc host` 면 `IPC_HOST=1` + 공유 메모리 사용 가능).
- DaBai DC1 이 v1.5.8 `dabai.launch.py` 로 잡히는지 (호스트도 같은 판이므로 아마 됨).

## 8. 위험
- **호스트 Humble 스크립트는 여전히 섞인다:** 실행기(`demo_runner`), `ts_sense`, 음성은 호스트 Humble 에서 `ROS_LOCALHOST_ONLY=1` 로 센서를 읽었다. 센서가 컨테이너(도메인 0, UDP)로 가면 이 스크립트들은 `ROS_LOCALHOST_ONLY=0`·도메인 0·UDP 로 바꿔야 하고, 그래도 Humble↔Jazzy 사이다. 섞임을 완전히 없애려면 이 스크립트들도 Jazzy 컨테이너로 옮겨야 한다 (다음 일).
- **같은 네트워크 노출:** 도메인 0 + localhost 제한 없음 → 학교 와이파이·Tailscale 의 다른 ROS 와 섞일 수 있다. 팔과 함께 다른 도메인 번호로 옮기는 것을 검토.
- **카메라를 UDP 로 보내면 무겁다:** 색 640×480×30 fps ≈ 28 MB/s, 깊이 ≈ 18 MB/s, 색 점구름은 그보다 훨씬 크다. 호스트에서는 같은 Humble 끼리 공유 메모리였다. CPU 가 넘치면 점구름 끄기(`enable_colored_point_cloud`) 또는 `IPC_HOST=1` + 공유 메모리.
- **라이다 방향 설정이 틀리면 거울상 스캔** → 장애물 정지가 반대쪽을 본다. 5-5 의 손 시험을 꼭 한다. 처음 주행은 바퀴를 띄우고, 바닥 주행은 닫힌 고리 + 장애물 정지 + 카메라 확인으로만.
- **USB 번호가 바뀌면** 컨테이너 장치 연결이 끊긴다 (`remove` → `create`, 또는 `DEV_MODE=privileged`).
- **장치 동시 사용 불가:** 호스트 teleop 과 컨테이너가 같은 직렬 포트를 같이 열면 바퀴 명령이 섞인다. `up` 은 호스트 프로세스가 남아 있으면 거부한다.
- **imu_link TF 이중 발행:** limo_base(정적 0,0,0)와 URDF(0,0,−0.1)가 같은 프레임을 낸다 (호스트도 같을 수 있음, 5-2 에서 확인).
- 데스크탑 시험은 가짜 하판·장치 없음 상태다. 실제 직렬 타이밍, 라이다·카메라 드라이버의 arm64 실행은 LIMO 에서 처음 본다.

## 파일
| 경로 | 내용 |
|---|---|
| `limo_jazzy/limo_jazzy_bringup/` | ROS 패키지: launch, `config/ekf.yaml`, `config/ydlidar_limo.yaml`, LIMO URDF |
| `limo_jazzy/docker/Dockerfile`, `build_image.sh` | 이미지 (ros:jazzy-ros-base + apt + 고정 커밋 소스 + 패치 + colcon) |
| `limo_jazzy/docker/limo_jazzy.repos`, `fetch_sources.py`, `patches/` | 소스 고정 커밋, 얕게 받기, 패치 2개 |
| `limo_jazzy/docker/limo_jazzy.sh` | 호스트 상태·끄기, 컨테이너 만들기(장치 넘기기)·켜기·끄기·점검·지우기 |
| `limo_jazzy/tools/capture_host_reference.sh` | LIMO 호스트 원본 읽기만 해서 모으기 |
| `limo_jazzy/tools/check_limo_topics.py` | 주기·frame·scan 각도·TF 나무 점검 (PASS/FAIL) |
| `limo_jazzy/tools/fake_limo_mcu.py` | 데스크탑용 가짜 LIMO 하판 (직렬 규약 흉내) |

데스크탑에서 다시 시험: `~/limo_jazzy_ws` 에서 `source /opt/ros/jazzy/setup.bash; source deps_env.sh; source install/setup.bash`,
`python3 limo_jazzy/tools/fake_limo_mcu.py /tmp/ttyLIMO_FAKE &` → `ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=../tmp/ttyLIMO_FAKE lidar:=false camera:=false` → `python3 limo_jazzy/tools/check_limo_topics.py 8`.
