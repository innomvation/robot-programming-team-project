# LIMO 바퀴·센서를 Jazzy 컨테이너로 옮기기 (포팅 준비·배포 절차)

**결론:** LIMO 호스트(Ubuntu 22.04, ROS 2 Humble)에서 `ros2 launch wego teleop_launch.py viz:=true` 로 돌던 바퀴·센서 스택을
ROS 2 Jazzy 컨테이너 `limo_jazzy` 에서 돌릴 준비를 데스크탑에서 끝냈다. 필요한 패키지는 모두 Jazzy 에서 빌드되고(고친 곳 4군데),
가짜 하판(MCU)으로 `/odom` 50 Hz · `/imu` 100 Hz · `/odometry/filtered` 30 Hz · rosbridge 까지 확인했다.
라이다·카메라는 데스크탑에 실물이 없어 "켜지고 장치를 기다리는 것"까지만 봤다. LIMO 에서는 **원본 설정을 읽어 비교 → 이미지 빌드 → 호스트 launch 끄고 컨테이너 켜기 → 점검** 순서로 하고, 약 1시간 30분~2시간 30분 걸릴 것으로 본다.
**11-19 추가 (9절):** 호스트 Humble 에 남던 우리 프로그램(자율 실행기 `ts_demo`, 안전 이동 `safe_move.py`, 음성 `ts_voice`)도 같은 이미지의 두 번째 컨테이너 `ts_apps` 로 옮길 준비를 했다.
끝 상태는 **LIMO 호스트에 ROS 프로그램 0개** (`limo_jazzy.sh host-ros` 로 확인). 데스크탑 Jazzy 에서 가짜 하판·가짜 라이다/깊이로 실행기 check·dry, safe_move turn/drive·장애물 정지, 음성 재생까지 확인했다. LIMO 에서 약 1시간~1시간 30분 더 걸린다.

- 지킬 것: LIMO **호스트에서 apt/dpkg 금지, `wego_ws` 수정 금지.** 설치·빌드는 모두 컨테이너(이미지) 안에서. 프로세스는 PID 로만 끈다.
- 되돌리기는 컨테이너를 끄고 호스트 launch 를 원래대로 켜면 끝이다 (호스트를 하나도 안 바꾸므로).
- 파일: 저장소 `limo_jazzy/` (ROS 패키지 `limo_jazzy_bringup`, `docker/`, `tools/`). `table_setting_ws` 밖에 둬서 팀 빌드·rosdep 에 영향이 없다.

## 1. 왜 하나
팔(OMX-F)은 이미 LIMO 위 Jazzy 컨테이너에서 돌고, 바퀴·센서는 호스트 Humble 에서 돈다. 그래서 둘 사이에서
- 공유 메모리로는 데이터가 안 넘어가고 UDP 로만 통한다 (`fastdds_udp.xml`, 11-02 확인),
- 호스트 센서는 `ROS_LOCALHOST_ONLY=1`, 팔은 도메인 0 이라 실행기가 rclpy 컨텍스트를 둘 만든다 (`limo_demo_runner.md` "ROS 연결"),
- TF 가 두 그래프로 갈라진다.

바퀴·센서도 Jazzy 로 옮기면 같은 배포판·같은 도메인 하나가 된다. 그리고 호스트에서 Humble 로 돌던 우리 프로그램(실행기·safe_move·음성)도 `ts_apps` 컨테이너로 옮겨서 섞임을 없앤다 (9절). 그러면 호스트에는 docker 와 파일만 남는다.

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
| `/camera/camera` (`astra_stereo_u3.launch.py`, 호스트와 같게 인자 없음) | `/camera/color/image_raw` 640x480@30, `/camera/depth/image_raw` 640x400@30 (등록 안 함), `/camera/depth/points` | 11/19 호스트 원본 확인 (SUMMARY.md). 점구름은 `camera_pointcloud:=false` 로 끈다 (10절) |
| `/ekf_filter_node_odom` | `/odometry/filtered` 30 Hz + odom→base_link | `config/ekf.yaml` = 호스트 `limo_ekf.yaml` 그대로 (11/19) |
| `/limo/robot_state_publisher` + `/limo/joint_state_publisher` | base_link·laser_link·imu_link·바퀴. 토픽은 `/limo/joint_states`·`/limo/robot_description` (팔의 `/joint_states`·`/robot_description` 과 안 겹치게, 11-19) | LIMO URDF |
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
# 장치 이름은 ~/limo_jazzy/limo_jazzy.env 에 적어 둔다 (boot 도 읽음). 라이다는 번호(/dev/ttyUSB0) 대신 by-id — 번호면 create 가 거부
printf 'LIMO_BASE_DEV=/dev/<5-2 에서 정한 것>\nLIMO_LIDAR_DEV=/dev/serial/by-id/<라이다>\n' > ~/limo_jazzy/limo_jazzy.env
bash limo_jazzy.sh create
bash limo_jazzy.sh up                 # 컨테이너 안에서 launch (백그라운드, /tmp/bringup.pid)
bash limo_jazzy.sh log 80
bash limo_jazzy.sh check 15           # 아래 체크리스트 자동 점검
```
장치 넘기기 (`create` 가 하는 것):
- 바퀴 직렬: `--device <실제 장치>:<같은 이름>` (컨테이너 안 이름 = launch `base_port`).
- 라이다 USB 직렬: `--device <실제 장치>:/dev/ydlidar`. 호스트 udev 별칭(`/dev/ydlidar` 등)이 없으면 `/dev/serial/by-id/...` 를 준다. 팔의 U2D2·OpenRB(by-id 이름에 ROBOTIS·OpenRB·U2D2·FTDI)와 같은 장치이면 `create` 가 거부한다. 손목 카메라(`/dev/video*`, `/dev/v4l/by-id/*USB_2.0_Camera*`)는 넘기지 않는다 (physical_ai_server 것). 컨테이너를 만들 때 실제 장치(`/dev/ttyUSB0` 등)로 고정되므로 **USB 를 다시 꽂아 번호가 바뀌면 `remove` → `create`**.
- 카메라 USB (Orbbec, libusb·LibUVC 방식): `-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' -v /run/udev:/run/udev:ro`. 컨테이너 안은 root 라 udev 권한 규칙은 필요 없다.
- udev 규칙: **호스트에 새로 깔지 않는다** (호스트 수정). 호스트에 이미 있는 규칙(wego 설치 때 들어간 것, 5-1 에서 목록 저장)과 별칭을 그대로 쓴다.
- 카메라가 안 잡히면: `bash limo_jazzy.sh remove && DEV_MODE=privileged bash limo_jazzy.sh create` (`--privileged -v /dev:/dev`, 모든 장치).
- 통신: `--network host`, 기본 `ROS_DOMAIN_ID=0`, `rmw_fastrtps_cpp`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (팔 드라이버가 11/16·11/18 실물에서 Fast DDS·도메인 0 이었음; 컨테이너끼리 공유 메모리 문제 피하기), `FASTRTPS_DEFAULT_PROFILES_FILE` 루프백 XML + `SUBNET` (9-5, `LOCALHOST` 는 컨테이너끼리 0 개). 5-2 에서 다르면 바꾼다.
- 포트: `up` 은 9091 을 누가 이미 쓰면(호스트 rosbridge) 거부한다. 9092(팔 rosbridge, physical_ai_server)는 건드리지 않는다.

### 5-5. 확인 체크리스트
`limo_jazzy.sh check 15 --arm` 이 1~5 를 자동으로 PASS/FAIL 로 찍는다. 기준은 호스트 실측값.
1. `/scan`: 8~12 Hz, frame `laser_link`, 각도 −110°~+110°, 빔 248±3, 빈 빔 0.0. **그리고 눈으로**: 손을 로봇 앞·왼쪽에 대고 RViz(데스크탑 `~/limo_viz` 방식) 에서 같은 방향에 보이는지 (reversion/inverted 가 틀리면 거울상 → 장애물 정지가 엉뚱한 쪽을 봄).
2. `/odom` 40~60 Hz, `/imu` 80~120 Hz, `/odometry/filtered` 25~35 Hz (frame odom). 바퀴 띄운 채 `/cmd_vel` 0.05 m/s 를 1 s 만 → odom 이 늘었다 멈추는지.
3. 카메라: `/camera/color/image_raw`·`/camera/depth/image_raw`(등록 안 함이라 frame 은 depth 쪽) 20~35 Hz, 색 frame `camera_color_optical_frame`, `/camera/depth/points`(점구름을 껐으면 없음) 나옴, `camera_info` 의 fx≈490.9·cx≈317.5·cy≈217.4 (호스트 값).
4. TF 하나: 뿌리 프레임이 `odom` 하나, base_link·laser_link·imu_link·camera_link·camera_color_optical_frame 이 모두 이어짐.
5. 팔과 같은 그래프: 같은 도메인에서 `/joint_states` 에 joint1..5·gripper 가 보이고 **바퀴 관절은 안 섞이고**(바퀴는 `/limo/joint_states`), **팔 데몬 `/ts/arm/status` 가 2 Hz 넘게 보이고**(통신 설정을 바꿔도 팔이 보이는지), `arm_tf:=true` 로 켰을 때 `link1`·`end_effector_link` 뿌리도 `odom`.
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
호스트는 하나도 안 바꿨으므로 이것으로 원래 상태다. 이미지까지 지우려면 `docker image rm limo-jazzy:0.2` (+ `ros:jazzy-ros-base`).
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
- (11/19 해결: 바퀴·라이다·EKF·받침 TF 는 호스트 원본 값으로 채움, 10절)
- 팔 컨테이너의 IPC 설정 (`ipc host` 면 `IPC_HOST=1` + 공유 메모리 사용 가능).
- 호스트와 같은 `astra_stereo_u3.launch.py` (v1.5.8) 가 컨테이너에서 DaBai DC1 을 잡는지 (실물).

## 8. 위험
- **호스트 Humble 스크립트:** 실행기·safe_move·음성도 `ts_apps` 컨테이너로 옮긴다 (9절). 센서만 옮기고 이것들을 호스트에 두면 Humble↔Jazzy 가 섞이므로 **센서와 같은 날 같이 옮긴다.**
- **같은 네트워크 노출:** 우리 컨테이너는 `LOCALHOST` 범위라 바깥에서 안 보인다. 팔 컨테이너는 아직 도메인 0 + `SUBNET`(기본) 이라 학교 와이파이·Tailscale 의 다른 ROS(도메인 0)와 섞일 수 있다 → 9-5 제안.
- **카메라를 UDP 로 보내면 무겁다:** 색 640×480×30 fps ≈ 28 MB/s, 깊이 ≈ 18 MB/s, 색 점구름은 그보다 훨씬 크다. 호스트에서는 같은 Humble 끼리 공유 메모리였다. CPU 가 넘치면 점구름 끄기(`enable_colored_point_cloud`) 또는 `IPC_HOST=1` + 공유 메모리.
- **라이다 방향 설정이 틀리면 거울상 스캔** → 장애물 정지가 반대쪽을 본다. 5-5 의 손 시험을 꼭 한다. 처음 주행은 바퀴를 띄우고, 바닥 주행은 닫힌 고리 + 장애물 정지 + 카메라 확인으로만.
- **USB 번호가 바뀌면** 컨테이너 장치 연결이 끊긴다 (`remove` → `create`, 또는 `DEV_MODE=privileged`).
- **장치 동시 사용 불가:** 호스트 teleop 과 컨테이너가 같은 직렬 포트를 같이 열면 바퀴 명령이 섞인다. `up` 은 호스트 프로세스가 남아 있으면 거부한다.
- **imu_link TF 이중 발행:** limo_base(정적 0,0,0)와 URDF(0,0,−0.1)가 같은 프레임을 낸다 (호스트도 같을 수 있음, 5-2 에서 확인).
- 데스크탑 시험은 가짜 하판·장치 없음 상태다. 실제 직렬 타이밍, 라이다·카메라 드라이버의 arm64 실행은 LIMO 에서 처음 본다.

## 9. 우리 프로그램도 Jazzy 로 — 끝 상태 "호스트 ROS 프로그램 0개" (2026-11-19)
**결론:** 호스트 Humble 에서 `ROS_LOCALHOST_ONLY=1` 로 돌던 우리 프로그램 3개를 **같은 이미지(`limo-jazzy:0.2`)의 두 번째 컨테이너 `ts_apps`** 로 옮긴다.
센서 컨테이너 `limo_jazzy`·`ts_apps`·팔 컨테이너가 모두 Jazzy·도메인 0·Fast DDS(UDPv4)라 한 그래프가 되고, 우리 컨테이너는 발견 범위를 `LOCALHOST` 로 둬서 바깥 ROS 와 섞이지 않는다.
실행기의 "컨텍스트 둘(ROS_LOCALHOST_ONLY 1/0)" 우회는 **없앤다** (근본 원인 = 배포판·통신 설정이 둘로 갈라진 것이 사라지므로).

### 9-1. 옮기는 것
| 프로그램 | 예전 (호스트 Humble) | 이제 (`ts_apps`, Jazzy) |
|---|---|---|
| 자율 실행기 `ts_demo` (`demo_runner.py`, `demo.sh`, nav 3개) | `~/ts_demo/scripts/demo.sh` (Humble source, 컨텍스트 둘) | `limo_jazzy.sh demo <demo.sh 인자>` → 컨테이너 안에서 같은 `~/ts_demo/scripts/demo.sh` (호스트 폴더 연결, 경로 같음) |
| 안전 이동 `safe_move.py` | `~/ts_sense/safe_move.py` | `limo_jazzy.sh move turn 30` / `move drive 0.3 [속도]` → 이미지 안 `/opt/ts_apps/safe_move.py` (저장소 `limo_jazzy/apps/`) |
| 음성 `ts_voice` (`say_node`, PR #53) | `colcon build` 후 `ros2 run ts_voice say_node` | `limo_jazzy.sh voice-up` → 소스 폴더 `~/table_setting_ws/src/ts_voice` 를 읽기 전용으로 연결, 빌드 없이 `ts_voice.say_node:main` |

호스트에 남는 것: 파일(`~/ts_demo`, `~/ts_sense`, `~/ts_sim`, `~/ts_vision_src`, `~/ts_vision_teach`, `~/ts_backup`, `~/.config/ts_*`, `~/.local/share/ts_voice`), docker, crontab `@reboot limo_boot.sh` 한 줄. **ROS 프로그램은 0개.**

### 9-2. 컨테이너를 어떻게 나누나 (비교 → 권장)
| | A. 팔 이미지(open_manipulator·physical_ai_server)에 넣기 | B. 센서 컨테이너 `limo_jazzy` 하나에 같이 | **C. 같은 이미지, 컨테이너 둘 (`limo_jazzy` + `ts_apps`)** |
|---|---|---|---|
| 이미지 | ROBOTIS 이미지를 고침 → 팔 세션 영역, 업데이트 때 깨짐 | 하나 | 하나 (`limo-jazzy:0.2`) |
| 장치 | 팔 장치(U2D2·손목 카메라)와 한 컨테이너 | 센서 장치 + `/dev/snd` 한 곳 | 센서 = 바퀴·라이다·USB 카메라 / 앱 = `/dev/snd` 만 |
| 다시 만들기 | 팔 드라이버까지 멈춤 | USB 번호가 바뀌어 `remove`→`create` 하면 실행기·음성도 같이 죽음 | 서로 따로 (센서를 다시 만들어도 음성은 그대로) |
| 권한 | 팔 컨테이너 권한 그대로 | root + 장치 전부 | 센서 = root, 앱 = **호스트 사용자 번호**(로그·자리 기록 파일 주인이 wego) |
| 코드 갱신 | 팔 배포 스크립트에 섞임 | 이미지 다시 빌드 또는 연결 | 실행기·음성은 호스트 폴더 연결 → `deploy_demo.sh`·scp 그대로, 이미지 안 다시 만듦 |
| 단점 | 팔 쪽 사람과 계속 조율해야 함 | 실패가 번짐 | 컨테이너 하나 더 (메모리 수십 MB, 9-8 에서 잼) |

**권장: C.** 같은 이미지라 Jazzy·Fast DDS·패키지 판이 센서와 똑같고, 실패·다시 만들기·권한이 나뉜다. 팔 컨테이너는 그대로 둔다 (팔 세션 확정: 도메인 0·UDPv4·fastrtps·`/ts/arm/*`·9092 유지).

### 9-3. Jazzy 에서 고친 것
| 무엇 | 증상 / 이유 | 고친 것 | 어디 |
|---|---|---|---|
| 실행기 컨텍스트 둘 | Humble 때 센서(LOCALHOST_ONLY=1)와 팔(0)이 갈라져 있어서 만든 우회. Jazzy 한 그래프에서는 필요 없고, `ROS_LOCALHOST_ONLY` 는 Jazzy 에서 폐기 예정 (rcl 경고: "ROS_LOCALHOST_ONLY is deprecated but still honored") | 컨텍스트·노드 하나 (`self.net = self.lo`), 멈춤·주문 구독도 한 번만 | `apps/patches/ts_demo_jazzy.patch` |
| 실행기 종료 abort | Jazzy 에서 다른 스레드가 `spin_once` 중일 때 `executor.shutdown()` 하고 끝내면 `terminate called without an active exception` → SIGABRT·코어. 데스크탑 최소 재현 12번 중 11번, 실행기 `check` 4번 중 4번 | `close()`: 바퀴 0 → `rclpy.try_shutdown()` (spin_once 가 `ExternalShutdownException` 으로 빠짐) → 스레드 join. 고친 뒤 10번 중 0번 | 같은 패치 |
| `demo.sh` | `source /opt/ros/humble/setup.bash`, `ROS_LOCALHOST_ONLY=1` (teach·legs·stop) | `/opt/ros/${ROS_DISTRO:-jazzy}`, LOCALHOST_ONLY 지움 (통신 값은 limo_jazzy.sh 가 넣음) | 같은 패치 |
| safe_move Ctrl+C | rclpy 기본 신호 처리는 Ctrl+C 때 컨텍스트를 먼저 꺼서, `finally` 의 바퀴 0 발행이 실패할 수 있음 | `SignalHandlerOptions.NO` + 파이썬 KeyboardInterrupt, SIGTERM 도 같게 → 시험: 회전 중 SIGINT·SIGTERM 뒤 odom 속도 0 | `apps/safe_move.py` |
| safe_move 자세 끊김 | EKF·바퀴 노드가 죽으면 마지막 자세로 40 s 동안 계속 명령 | 자세가 0.5 s 넘게 안 오면 멈추고 `자세(odom) 끊김` (시험: 회전 중 EKF 멈춤 → 30° 에서 정지) | 같은 파일 |
| LIMO 관절 토픽 | 팔도 `/joint_states`·`/robot_description` 을 씀 → 한 그래프에서 겹침 | LIMO 쪽 rsp·jsp 를 namespace `limo` 로 (`/limo/joint_states`). `/tf` 는 함께 쓰고 `arm_tf` 하나로 이음 | launch |
| ts_voice | Jazzy 빌드·실행 그대로 됨 (`colcon build` 경고 0, `test_voice.py` 3개 OK). **코드 안 고침** | — | — |

**패치 적용 (임시 → 대체 계획):** 실행기 파일은 `feature/limo-demo-runner` 에서 다른 세션이 작업 중이라 이 브랜치에서 고치지 않았다. 패치는 11-19 00:20 그 브랜치 작업 트리(HEAD 6bb74e9 + 수정 중)에 `git apply --check` 로 맞는 것을 확인했다.
- **대체 계획(근본):** demo 브랜치 담당이 이 패치를 그 브랜치에 커밋한다 → `deploy_demo.sh` 그대로.
- 그 전까지만 (임시): 배포한 LIMO 사본에 `patch -d ~/ts_demo -p4 < ~/limo_jazzy/apps/patches/ts_demo_jazzy.patch`. `limo_jazzy.sh demo` 는 `demo.sh` 에 아직 `/opt/ros/humble` 이 있으면 거부한다.

### 9-4. 소리 장치 (ts_voice)
- `/dev/snd` 를 `--device` 로 넘기고, 컨테이너는 호스트 사용자 번호로 돌므로 **호스트 `audio` 그룹 번호**를 `--group-add` 로 준다 (`getent group audio`).
- ts_voice 는 카드 번호 대신 **이름**으로 스피커 두 대를 찾는다 (`/proc/asound/cards` 에서 `GeneralPlus`, `USB PnP Audio Device`). 그런데 docker 는 기본으로 `/proc/asound` 를 가린다
  (moby `daemon/pkg/oci/defaults.go` 의 `defaultLinuxMaskedPaths` 에 `/proc/asound`). 그래서 `ts_apps` 는 `--security-opt systempaths=unconfined` 로 만든다 (`/proc` 가리기를 끔).
  - 대가: 컨테이너 안에서 `/proc/sys` 등이 쓰기 가능해진다 (사용자 번호가 wego 라 root 쓰기 파일은 여전히 못 씀). `ts_apps` 에만 쓴다.
  - 더 좁은 해결 (송우주 확인 필요, ts_voice 고침): 카드 목록 파일 경로를 파라미터로 받게 하면 `-v /proc/asound/cards:/run/asound_cards:ro` 처럼 읽기 파일 하나만 넘길 수 있다 → 그때 `systempaths=unconfined` 를 뺀다.
- 이미지에 `espeak-ng` 가 들어가서 **목록 밖 문장(도움 요청)도 읽는다** (호스트에는 apt 금지라 없었음).
- LIMO 에서 확인할 것: `limo_jazzy.sh apps-status` 에 카드 두 개가 보이는지, `voice-up` 시작 로그의 `출력 장치: plughw:N,0, plughw:M,0`, PulseAudio/PipeWire 가 카드를 잡고 있지 않은지 (`capture_host_reference.sh` 가 모음). 호스트 say_node 를 끄지 않고 켜면 같은 카드를 둘이 열려다 "장치 사용 중" 이 날 수 있다.

### 9-5. 통신 설정 (11/23 밤 최종: Jazzy 표준 LOCALHOST + 모든 컨테이너 `--ipc host`·root)
**결론.** LIMO 안 ROS 컨테이너 4개(`limo_jazzy`, `ts_apps`, `open_manipulator`, `physical_ai_server`)를 모두 `--network host --ipc host`, 같은 사용자(root)로 두고
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 를 쓴다 (`NET_SCOPE=local`, 기본). 공유 메모리 + 루프백이라 와이파이·IP 와 무관하고, 중계 프로그램(Discovery Server)이 없다.
아래 "루프백 UDP XML" 방식(`NET_SCOPE=lo`)과 옛 `SUBNET` 은 비상용으로만 남긴다.

**원인.**
- 11/19 "LOCALHOST 면 컨테이너끼리 0 개"는 LOCALHOST 탓이 아니었다. rmw_fastrtps 의 LOCALHOST 는 공유 메모리를 쓰는데, 컨테이너의 `/dev/shm` 이 서로 다르거나(ipc private) 사용자가 다르면 통하지 않는다.
- 루프백 XML 방식은 `lo` 에 멀티캐스트가 없어 initialPeers 유니캐스트로만 서로 찾는다. 실물에서는 일부 짝만 찾았고, 와이파이를 바꾼 뒤 팔 → ts_apps 방향이 끊겼다 (11/23 17:1x).
- robotis 이미지의 `setup.bash` 는 `ROS_AUTOMATIC_DISCOVERY_RANGE` 가 비어 있으면 `SUBNET` 을 넣는다. 그래서 `arm_daemon.sh`(setup 을 먼저 source)는 드라이버 값을 복사하지 못하고 SUBNET 으로 켜졌다. `limo_boot.sh` 가 데몬에도 범위를 직접 준다.

**데스크탑 재현 (컨테이너 둘, `osrf/ros:jazzy-desktop`, 도메인 79, LOCALHOST, `ros2 topic pub` → `echo` 15 s 받은 수).**

| 조건 | 받은 수 |
|---|---|
| `--ipc host`, root / root | 61 |
| `--ipc host`, uid 1000 / 1000 | 61 |
| `--ipc host`, root / 1000 | 0 |
| ipc 따로(기본), root / root | 0 |
| `--ipc host`, root / 1000, `umask 000` | 0 |
| `--ipc host`, root / root, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 강제 | 61 |
| ipc 따로, root / 1000, UDPv4 강제 | 0 |
| `--ipc host`, 발행 LOCALHOST / 구독 SUBNET | 61 |

**실물 시험 (11/23 17:49, 실행기 대기).** ts_apps 안 기록기(`~/ts_demo/logs/wifi_off2_174307.log`, 1초마다 받은 수 + `wlP1p1s0` 상태)에서
와이파이 `down` 28 초 (끝에는 IP 도 사라짐) 동안 팔 상태 5 Hz, `/odometry/filtered` 30 Hz, `/scan` 10 Hz 가 한 초도 빠지지 않았다 (900 초 중 부족 1 초 = 기록기 시작).

**배포 순서 (리드 입회, 실행기 정지).**
1. `bash ~/ts_sim/scripts/arm_safe_stop.sh --kill` (팔 내려놓고 팔 쪽 끔)
2. `bash ~/ts_sim/scripts/recreate_ipc_host.sh --apply` (physical_ai_server 를 commit 백업 뒤 `--ipc host` 로 다시 만듦, 안의 파일 유지)
3. `limo_jazzy.sh down; remove; apps-remove; create; apps-create` (두 컨테이너 `--ipc host`, ts_apps 는 root)
4. `bash ~/ts_sim/scripts/limo_boot.sh` → `limo_jazzy.sh demo serve --live`
5. 확인: `limo_jazzy.sh demo check` 에서 자세·스캔·팔 상태 받음. 이미 켜져 있는 프로세스는 옛 설정을 유지하므로, 설정을 바꾼 뒤에는 `loc`·`voice`·`app-bridge` 도 down → up.

**남는 것.** ts_apps 가 root 라 새로 생기는 로그·기록 파일 주인이 root 다 (wego 는 읽기 가능). 옛 방식은 `APPS_USER=1000:1000` (그러면 공유 메모리가 안 통함).
노트북 RViz 는 DDS 직접 연결이 안 되므로 `~/limo_viz/start.sh relay` (9091 rosbridge) 로 본다.

#### (이전 판, 비상용) 루프백 UDP XML (`NET_SCOPE=lo`)
| 무엇 | 값 | 이유 |
|---|---|---|
| `ROS_DOMAIN_ID` | 53 (`TS_ROS_DOMAIN_ID`) | 팀 전용, 다른 팀 LIMO 와 안 섞임 (12절) |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | 팔과 같게 |
| `FASTRTPS_DEFAULT_PROFILES_FILE` | `fastdds_localhost_udp.xml` (`NET_SCOPE=lo`, 기본) | 소켓을 127.0.0.1 UDP 에만 연다. 공유 메모리 끔. 와이파이·Tailscale 인터페이스와 무관 |
| `FASTDDS_BUILTIN_TRANSPORTS` | `UDPv4` | XML 과 같이 (공유 메모리 안 씀) |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` 그대로 (**LOCALHOST 로 바꾸지 말 것**) | XML 이 주소를 127.0.0.1 로 묶으므로 범위 값은 와이파이와 무관. LOCALHOST 는 rmw_fastrtps 가 공유 메모리를 켜서 컨테이너끼리 0 개 (아래) |
| `ROS_STATIC_PEERS` | 기본 없음. `TS_DESKTOP_DDS=1` 일 때만 `TS_STATIC_PEERS` | 데스크탑은 rosbridge(9091/9092/9093, TCP)로 붙는다. DDS 직접 연결(RViz, 13절)은 선택 사항 |
| `ROS_LOCALHOST_ONLY` | 쓰지 않음 | Jazzy 에서 폐기 예정 |

**왜 임시가 아닌가 (근본 원인, 11/23):** 전에는 `SUBNET`+`UDPv4` 라 DDS 가 와이파이 인터페이스에 붙었다. 와이파이를 바꾸면(IP·인터페이스가 바뀜) 컨테이너끼리(센서·실행기·팔) DDS 가 깨져 실행기가 odom 과 팔 상태를 잃었다. 게다가 `ROS_STATIC_PEERS`(데스크탑 Tailscale)도 모든 프로세스에 들어가 있었다.
LIMO 안 통신은 같은 컴퓨터 안이므로 외부 인터페이스가 필요 없다. 그래서 루프백 UDP 로 고정했고, 바깥 길은 rosbridge(TCP) 웹소켓만 남긴다.

**데스크탑 시험 (11/23, 컨테이너 둘, `--network host`, 도메인 79, 서로 다른 /dev/shm, rclpy 발행·구독 14초):**
| 설정 | 받은 수 | 소켓 |
|---|---|---|
| 기본 SUBNET + UDPv4 (옛) | 61 | 0.0.0.0 (와이파이 인터페이스 포함) |
| 기본 LOCALHOST | **0** | 공유 메모리 파일 10 개 |
| **XML + SUBNET + UDPv4 (채택)** | **56** | **127.0.0.1 만** (239.255.0.1 은 멀티캐스트 수신 그룹 주소) |
| XML + LOCALHOST (±UDPv4) | **0** | 공유 메모리 파일 10 개 (rmw 가 공유 메모리를 다시 켬) |
→ LOCALHOST 는 XML 이 있어도 안 된다. 실물(LIMO)에서 와이파이를 바꾸는 시험은 리드가 로봇 앞에서 한다 (아래 배포 순서 마지막).
참고: `ros2 topic echo` 는 데몬(데몬이 옛 환경으로 남음) 때문에 XML 환경에서 토픽을 못 찾는 것처럼 보일 수 있다. 시험은 rclpy 노드로 했다.

**배포 순서 (LIMO, 로봇 앞에서 리드가, 실행기·Nav2 가 안 도는 때):**
1. 코드 넣기: 이 저장소 `docker/limo_jazzy.sh`·`Dockerfile`(주석만)·`fastdds_localhost_udp.xml` 을 `~/limo_jazzy/docker/` 에, 팔 저장소 브랜치 `feature/arm-loopback-dds` 의 `limo_boot.sh` 를 `~/ts_sim/scripts/` 에 (정후 검토 뒤).
2. `~/limo_jazzy/limo_jazzy.env` 에서 `TS_STATIC_PEERS=...` 줄은 그대로 둬도 된다 (기본은 무시하고 경고). 지워도 된다.
3. 실행기·Nav2 끄기: `bash ~/limo_jazzy/docker/limo_jazzy.sh demo stop` (돌고 있으면).
4. 팔 먼저: `bash ~/ts_sim/scripts/limo_boot.sh restart-arm` (팔을 내려놓기 자세로 천천히 보낸 뒤 끄고 다시 켬. 이때 XML 을 두 팔 컨테이너 /tmp 에 복사하고 드라이버·데몬·rb9092·손목 노드를 루프백으로 켠다. 팔을 받치고 지켜볼 것).
5. 센서·앱 컨테이너: `limo_jazzy.sh down` (센서·9091) 후 `limo_jazzy.sh boot` (또는 센서 `up`, 앱 `app-bridge-up`). 새 환경 변수는 `docker exec` 마다 새로 들어가므로 컨테이너를 지울 필요는 없다. `ros-env` 에서 "XML 있음" 이 안 나오면 (옛 컨테이너) `apps-remove`·`remove` 뒤 `create`.
   **주의 (11/23 실물):** `boot` 는 이미 켜진 ts_apps 프로세스(위치 추정·nav_bridge·음성·9093)를 "이미 켜져 있음" 으로 건너뛰어 옛 환경 그대로 남긴다. 그래서 `loc-down`→`loc-up`, `voice-down`→`voice-up`, `app-bridge-down`→`app-bridge-up` 을 따로 돌린 뒤, 각 프로세스 환경에 `FASTRTPS_DEFAULT_PROFILES_FILE` 이 있는지 확인한다. CLI 용 `ros2 daemon` 도 옛 설정이면 `ros2 daemon stop` 후 다시 쓴다.
6. 실행기: `bash ~/limo_jazzy/docker/limo_jazzy.sh demo serve --live`.
7. 확인: `limo_jazzy.sh ros-env` (팔 드라이버의 `FASTRTPS_DEFAULT_PROFILES_FILE` 가 보이는지), `ss -ulnp | grep -E ':(2[0-9]{4}|[0-9]{5})'` 로 DDS 소켓이 127.0.0.1 뿐인지, 폰/데스크탑에서 9091·9092·9093 이 붙는지, 실행기가 odom·팔 상태를 받는지.
8. 와이파이 시험: 와이파이를 바꾸거나 껐다 켜도 `/odometry/filtered`, `/ts/arm/status` 가 계속 오는지 (바퀴·팔은 안 움직이는 상태로).
되돌리기: 옛 방식 = `NET_SCOPE=subnet` (센서·앱), `TS_NET_SCOPE=subnet` (limo_boot.sh). 데스크탑 DDS = `TS_DESKTOP_DDS=1`.

- 공식 설명: "LOCALHOST means a node will only try to discover other nodes on the same machine." 다른 컴퓨터의 노드는 그쪽이 `ROS_STATIC_PEERS` 로 이 컴퓨터를 지정해야만 붙는다
  ([ROS 2 Jazzy 문서 Improved Dynamic Discovery](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst) 의 "Different hosts" 표).
  `rmw_zenoh` 는 이 설정을 지원하지 않는다 (같은 문서) — 팔 컨테이너의 zenohd 는 켜져 있지만 RMW 는 fastrtps 라 상관없다.
- **같은 컴퓨터 안에서는 범위가 달라도 서로 보인다** (데스크탑 Jazzy, 도메인 38, 메시지 수): 보내는 쪽 SUBNET → 받는 쪽 LOCALHOST 59, LOCALHOST→SUBNET 58, LOCALHOST↔LOCALHOST 59, SUBNET↔SUBNET 61 (UDPv4·기본 전송 둘 다).
  그래서 **팔 컨테이너는 그대로(SUBNET) 둬도** 실행기가 `/ts/arm/*` 를 보고 팔이 `/tf` 를 본다 (데스크탑: SUBNET 가짜 팔 데몬의 `/ts/arm/status` 5.1 Hz 를 LOCALHOST 점검기·실행기가 받음).
- 바깥에서 들어오는 길은 **rosbridge 웹소켓만**: 9091 (센서 컨테이너, 모든 토픽 — RViz·데스크탑 디버그 **개발용**), 9092 (팔, MCP), **9093 (`ts_apps`, 휴대폰 리모컨 앱 전용, 허용 목록만)**. 셋 다 DDS 가 아니라 TCP 라 발견 범위와 무관하다.
  9093 은 `limo_jazzy/apps/rosbridge_app.launch.py` 로 띄운다 — 앱이 보낼 수 있는 것 `/ts/order`·`/ts/demo/stop`·`/ts/demo/assign`(식탁 번호 지정), 받을 수 있는 것 `/ts/demo/status`·`/ts/say`·`/ts/demo/scene`·`/odometry/filtered`·`/scan` 뿐이고 바퀴·팔 토픽과 서비스·액션은 막힌다 (데스크탑에서 `/cmd_vel`·`/ts/arm/stop` 보내기, `/ts/order` 엿듣기, 서비스 호출이 모두 거부됨을 확인). 비밀번호가 없어 같은 와이파이의 누구나 주문·정지는 보낼 수 있다. 토픽·JSON 형식은 앱 브랜치 `feature/limo-remote-app` 의 `app/limo_remote/README.md` 와 실행기 `limo_demo_runner.md` "리모컨 앱과 붙기" 가 기준. 데스크탑 BT 가 `/ts/say` 를 DDS 로 바로 보내던 방식은 LOCALHOST 에서는 안 된다 → rosbridge 로 보내거나, 꼭 DDS 로 해야 하면 그 컴퓨터만 `ROS_STATIC_PEERS` 로 지정한다.
- **남는 노출 (팔 세션에 제안):** 팔 컨테이너는 도메인 0·SUBNET 이라 같은 와이파이의 다른 ROS(도메인 0)가 `/ts/arm/run` 등을 볼 수 있다. `limo_boot.sh` 의 팔 드라이버·rb9092·손목 노드 `docker exec` 에 `-e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 를 더하면 막힌다 (데몬은 드라이버 환경을 복사하므로 따라옴). 위 시험대로 우리 쪽과는 계속 통한다.
- 확인: `limo_jazzy.sh ros-env` (우리 값과 팔 드라이버 값 비교), `limo_jazzy.sh check 15 --arm` (`/ts/arm/status` 보임).

### 9-6. 부팅 순서와 장치 충돌
1. 부팅 40 s 뒤 `limo_boot.sh` (팔): 컨테이너 대기 → zenohd → follower_ai → arm_daemon → rb9092 → wrist_vision_node (팔 세션, `~/rpt-armd` `docs/setup/arm_daemon.md` 9-12).
2. 그 **끝에 한 줄** (팔 세션이 `limo_boot.sh` 에 추가, 제안): `bash ~/limo_jazzy/docker/limo_jazzy.sh boot >> ~/ts_boot.log 2>&1`.
   `boot` 는 20 s 기다린 뒤 호스트 센서 프로세스(wego teleop 등)가 장치를 잡고 있으면 **아무것도 켜지 않고** 끝난다. 아니면 센서 컨테이너 → `ts_apps` → 음성 → 앱 rosbridge 9093 순서로 켠다 (앱 rosbridge 가 안 켜져도 센서·음성은 그대로 둔다). **실행기(바퀴를 움직이는 것)는 자동으로 켜지 않는다.** `~/ts_noauto` 가 있으면 건너뛴다 (팔과 같은 규칙).
3. 호스트 쪽 자동 시작(wego 대시보드 "센서 활성화" 등)이 있으면 **센서 컨테이너 전환 날에 끈다** — 무엇이 켜는지는 `capture_host_reference.sh` 의 "자동 시작" 칸(crontab·systemd·autostart·bashrc)에서 찾는다 (확인 필요). 끄기 전까지는 `boot` 가 위 2 의 검사로 물러난다.
4. 장치: 바퀴 `ttyTHS1`(확인 필요), 라이다 by-id, Orbbec 은 libusb(`/dev/bus/usb`), 소리 `/dev/snd`. 팔 U2D2(by-id)·손목 카메라(`/dev/v4l/by-id/*USB_2.0_Camera*-video-index0`)는 우리 컨테이너에 안 넘긴다. `DEV_MODE=privileged` 는 카메라 문제 풀 때만.
5. 포트: 9091 은 센서 컨테이너만 (호스트 rosbridge 가 있으면 `up` 이 거부, 개발용), 9092 는 팔, **9093 은 앱 전용** (`ts_apps`, `app-bridge-up`/`app-bridge-down`/`app-bridge-log`, 누가 쓰고 있으면 거부). `check` 끝에 9093 웹소켓 응답(HTTP 101)도 본다.

### 9-7. LIMO 에서 할 일 (5절 다음, 같은 날)
```bash
# (데스크탑) 이 브랜치 limo_jazzy/ 보내기 — 5-3 과 같음. 실행기 배포: deploy_demo.sh (demo 브랜치), 패치가 아직 없으면 9-3 의 임시 patch
bash ~/limo_jazzy/docker/limo_jazzy.sh host-ros             # 옮기기 전: 호스트 say_node·실행기·safe_move 목록 (PID 기록)
#   호스트 say_node·실행기는 PID 로 끈다 (kill -INT <PID>). 이름으로 죽이지 않는다
cd ~/limo_jazzy/docker
bash limo_jazzy.sh apps-create && bash limo_jazzy.sh apps-status   # 카드 두 개·uid 확인
bash limo_jazzy.sh voice-up                                          # 출력 장치 두 개 로그
bash limo_jazzy.sh app-bridge-up                                     # 앱 전용 rosbridge 9093 ("켜짐" = 웹소켓 101 응답). 휴대폰 앱 연결 설정에 LIMO IP·9093
docker exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ts_apps bash -c 'source /opt/ros/jazzy/setup.bash && ros2 topic pub --once -w 1 /ts/say std_msgs/msg/String "{data: \"1번 테이블 세팅을 시작합니다.\"}"'
bash limo_jazzy.sh demo check                                        # 자세·스캔·깊이·팔 상태 (읽기만)
bash limo_jazzy.sh demo dry --items plate                            # 계획만 (바퀴·팔·음성 안 보냄)
# 바퀴를 띄운 채(받침 위)로만:
bash limo_jazzy.sh move turn 30;  bash limo_jazzy.sh move drive 0.1 0.05   # 결과 JSON, 바퀴 멈춤 확인
bash limo_jazzy.sh check 15 --arm                                    # 센서 + 팔 /ts/arm/status + 관절 토픽 안 겹침
bash limo_jazzy.sh host-ros                                          # **PASS 호스트에 남은 ROS 프로그램 0 개** 여야 끝
bash limo_jazzy.sh load 30                                           # 팔 YOLO + Orbbec + 두 컨테이너 동시 부하 (9-8)
```
바닥 주행은 이 뒤에 리드 입회로, 닫힌 고리 + 장애물 정지 + 카메라 확인으로만 한다 (11/18 규칙).
되돌리기: `limo_jazzy.sh app-bridge-down; limo_jazzy.sh voice-down; limo_jazzy.sh apps-remove` → 5-6 → 호스트에서 예전 방식(백업해 둔 예전 `~/ts_demo`, `ros2 run ts_voice say_node`)으로. 그래서 배포 전에 `cp -a ~/ts_demo ~/ts_demo_humble_backup`.

### 9-8. 부하 측정 (Jetson Orin Nano 8 GB)
`limo_jazzy.sh load 30` = `docker stats`(컨테이너별 CPU·메모리·네트워크) + `free -m` + `tegrastats` 30 s + CPU 상위 10개. 세 번 잰다: ① 팔만(YOLO 손목 노드 포함) ② + 센서 컨테이너(Orbbec·점구름) ③ + ts_apps(실행기 dry 반복). 기준: CPU 합 80 % 아래, 남은 메모리 1 GB 위 (추정 기준, 리드 확인 필요). 넘으면 먼저 색 점구름 끄기(`enable_colored_point_cloud`), 그다음 깊이 fps 낮추기.

### 9-9. 데스크탑 시험 결과 (Ubuntu 24.04, Jazzy, 도메인 61 + LOCALHOST, docker 없음 → 컨테이너와 같은 환경 변수로 직접 실행, `LOCAL=1`)
| 시험 | 결과 |
|---|---|
| 가짜 하판 + bringup (라이다·카메라 끔) + `fake_sensors.py` → `check_limo_topics.py 8 --no-camera --arm` | `/scan` 10.0 Hz 248빔 ±110°, `/odom` 51 Hz, `/imu` 101 Hz, `/odometry/filtered` 30 Hz, TF 뿌리 odom 하나, `/limo/joint_states` 바퀴 4개, `/joint_states` 에 바퀴 없음, 가짜 팔 `/ts/arm/status` 5.1 Hz PASS (팔 TF 는 가짜라 없음) |
| safe_move turn 30 / −30 / 82 | 28.5° / −28.7° / 80.6° (가짜 EKF 지연, 실물 11/18 은 27→25.6°) |
| safe_move drive 0.6 (앞 0.8 m 벽) | 0.175 m 에서 `앞 장애물` 정지 (깊이 30~40 cm) |
| safe_move drive −0.3 / −0.15 | 거부 (`후진은 0.2 m 이하만`) / 0.145 m |
| safe_move 회전 중 SIGINT·SIGTERM, EKF 멈춤 | `중단` 후 odom 속도 0 / `자세(odom) 끊김` 30° 에서 정지 |
| 실행기 `demo check` (패치판) | 자세·스캔 248빔·깊이 640×480·팔 상태(가짜, SUBNET) 받음, 종료 코드 0 |
| 실행기 `demo detect` | 가짜 식탁 윤곽을 세상 좌표 (−0.29, −1.30) 로 찾음 (가짜 식탁 −0.3, −1.3). 식기함은 "애매" — 판별기는 다른 세션 작업 중 |
| 실행기 `demo dry --items plate` | 시작·사진·찾기·실패 알림·복귀 계획까지 끝까지 돌고 종료 코드 1 (식기함 못 찾음), abort 0 |
| 패치 전 실행기 (Jazzy) | ROS 는 되지만 (컨텍스트 둘 다 메시지 받음) `check` 종료 때 abort 2/2 → 9-3 패치 |
| 음성 (소스 폴더 PYTHONPATH, `voice-up`) | 목록 문장 재생 완료, 목록 밖 문장 → 기본 안내 (espeak-ng 없는 데스크탑), 카드 이름 두 개 → `plughw:1,0, plughw:0,0` 동시 재생 경로 |
| `limo_jazzy.sh` 문법 (`bash -n`), `host-ros` | 데스크탑에서 ROS 노드(librcl 올린 프로세스) 87개를 찾아 FAIL 로 찍음 (시뮬이 도는 데스크탑이라 맞음) |
| 못 한 것 | docker 가 데스크탑에 없어 이미지 빌드·`apps-create`·`/dev/snd` 넘기기·`systempaths` 는 LIMO 에서 처음 본다 |

데스크탑 재시험: `source /opt/ros/jazzy/setup.bash; source ~/limo_jazzy_ws/deps_env.sh; source ~/limo_jazzy_ws/install/setup.bash; export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4`
→ `python3 limo_jazzy/tools/fake_limo_mcu.py /tmp/ttyLIMO_FAKE_APPS &` → `ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=../tmp/ttyLIMO_FAKE_APPS lidar:=false camera:=false rosbridge:=false &`
→ `python3 limo_jazzy/tools/fake_sensors.py --world demo &` → `LOCAL=1 TS_ROS_DOMAIN_ID=61 bash limo_jazzy/docker/limo_jazzy.sh move turn 30` / `LOCAL=1 TS_DEMO_DIR=<패치한 ts_demo> ... demo check`.
가짜 하판 링크 이름은 시험마다 다르게 한다 (같은 `/tmp/ttyLIMO_FAKE` 를 다른 세션이 쓰고 있으면 덮어씀).

### 9-10. 걸리는 시간 (5절에 더해)
| 단계 | 예상 |
|---|---|
| 이미지 다시 빌드 (OpenCV·espeak-ng 추가, 받기 약 0.1~0.2 GB 추정) | 10~20분 |
| 실행기 배포·패치 확인, 호스트 프로그램 끄기 | 10분 |
| apps-create·소리 두 대 확인 | 10~20분 (카드 이름·권한이 처음엔 안 맞을 수 있음) |
| demo check·dry, safe_move 띄운 채 시험 | 15분 |
| check --arm, host-ros, 부하 3번 | 15분 |
| 재부팅 → boot 순서 확인 | 10~15분 |
| **합계** | **약 1시간 10분 ~ 1시간 30분** |

### 9-11. 위험
- **실행기 패치가 demo 브랜치에 안 들어가면** 배포마다 손 패치가 필요하고, 그 브랜치가 바뀌면 패치가 안 맞는다 → demo 브랜치 담당에게 넘김 (9-3).
- **`systempaths=unconfined`** (`ts_apps` 만): `/proc` 가리기를 끈다. ts_voice 가 카드 목록 파일 경로를 받게 되면 뺀다 (9-4).
- **소리 장치 동시 사용:** 호스트 say_node·PulseAudio 가 카드를 잡고 있으면 컨테이너 aplay 가 실패한다 → 호스트 것을 먼저 끈다.
- **wrist 사진 복사:** 실행기의 `wrist_files()` 는 `docker exec physical_ai_server` 를 부른다. 컨테이너 안에는 docker 가 없어 "복사 실패" 로 남고 진행은 계속된다 (로그 사진만 빠짐). docker 소켓을 넘기면 컨테이너가 호스트 전체를 쥐므로 넘기지 않는다 → 손목 노드가 사진을 공유 폴더에 쓰게 하는 쪽을 팔 세션과 정한다 (확인 필요).
- **팔 컨테이너 SUBNET 노출** (9-5 제안 전까지).
- **실물 처음:** 컨테이너 안 실행기의 실제 라이다·카메라 주기, 소리 카드, 부하는 LIMO 에서 처음 본다. 바닥 주행은 바퀴를 띄운 시험 뒤에 리드 입회로.

## 10. 2단계 반영 (2026-11-19, 데스크탑만, 원본 `limo_jazzy/host_ref/2026-11-19/SUMMARY.md`)
**반영한 것:** 바퀴 `ttylimo`(udev)=ttyTHS1·460800 (`LIMO_BASE_DEV` 기본 그대로) / 라이다 230400·sample_rate 4·reversion false·**inverted true**·intensity true·±110°·10 Hz, 장치는 by-id / EKF 이름 `ekf_filter_node_odom` + 호스트 yaml 그대로 / 카메라 `astra_stereo_u3` 기본값 / 받침 TF (0.2,0.1,0.06)→(0,0,0)→(0.03,-0.05,0).

**자동 시작 점검:** crontab 은 `@reboot` +20 s `wrist_cam_keep.sh`, +40 s `limo_boot.sh` (끝에서 `~/limo_jazzy/docker/limo_jazzy.sh boot`) → 경로·순서 맞음 (`boot` 가 호스트 센서가 장치를 잡고 있으면 물러남, `~/ts_noauto` 로 막음). 단 **`wrist_cam_keep.sh` 가 손목 `/dev/video2`, 본체 `video0/1/3` 으로 박혀 있다** — 번호는 부팅마다 바뀐다(11/18 은 video0). `limo_jazzy/tools/wrist_cam_keep.sh` 가 by-id 로 찾는 수정판 → 팔 세션이 호스트 것과 바꾸기. `limo_boot.sh` 는 이미 by-id. 우리 컨테이너에는 `/dev/video*` 를 안 넘긴다.
**소리:** USB PnP Audio Device = card 0 (`/dev/snd/by-id/usb-0c76_USB_PnP_Audio_Device-00`). ts_voice 는 번호가 아닌 카드 **이름**으로 찾으므로 번호가 바뀌어도 됨. pipewire/pulseaudio 사용자 서비스가 켜져 있어 카드를 잡고 있을 수 있음 → "장치 사용 중" 이 나면 먼저 의심.

**메모리 (7.4 GiB 중 가용 4.1, swap 3.7):** 호스트 지금 3.1 GiB 사용(팔 컨테이너 3개 + 손목 YOLO). 예상(추정, 실측 아님): 센서 컨테이너 0.6~1.0 GiB (Orbbec 점구름 포함이 큼) + `ts_apps` 0.3~0.5 GiB → 가용 약 2.5~3 GiB 남음. 호스트 wego teleop 을 끄고 옮기므로 그 몫(약 0.5~1 GiB)은 되돌아온다. 줄이는 순서:
1. `camera_pointcloud:=false` (limo_jazzy.sh up 뒤에 인자로, 또는 점구름을 안 쓰면 항상) 2. 색 점구름은 그대로 두고 깊이만 끄지는 않음(호스트 기본과 달라짐) 3. 이미지 토픽 구독자 없을 때 카메라 `camera:=false` 4. 빌드 중에는 팔 시험을 쉰다. 기준: 남은 메모리 1 GB 위 (9-8 `load 30` 으로 실측).
**디스크 (22 GB 여유, 이미지 약 3 GB):** 빌드 전후에 `CLEAN=1 bash docker/build_image.sh` 가 빌드 캐시·매달린 이미지를 지운다 (팔 이미지 3개는 안 건드림). 직접: `docker builder prune -f`, `docker image prune -f`, `df -h /`. 빌드 중 캐시로 일시적으로 +3~5 GB (추정) → 여유 10 GB 밑이면 멈춤.
**빌드 부하 줄이기 (팔 시험 중):** `LOW=1 bash docker/build_image.sh` = 병렬 2 (`make -j2`·`colcon --parallel-workers 2`) + 클라이언트 `nice -n 19`/`ionice -c3`. 컴파일은 dockerd 쪽에서 돌아 nice 가 직접 닿지 않으므로 줄이는 효과는 JOBS 쪽이 크다 (더 줄이려면 `JOBS_LOW=1`).

**실물에서만 확인 (teleop 꺼져 못 잰 것):** `/scan` 실제 빔 수·주기 (계산 추정 약 245빔/±110°, 11/6 실측은 248빔) 와 `inverted:=true` 방향(앞뒤·좌우가 시뮬/호스트와 같은지) / 노드 이름·param dump·QoS·camera_info / TF 그림 (imu_link 0 vs −0.1 어느 쪽이 이기나) / 카메라 점구름 토픽 이름(`/camera/depth/points` 추정)과 깊이 frame / 컨테이너 실제 메모리 / pipewire 의 소리 카드 점유.

## 11. LIMO 실물 포팅 결과 (2026-11-19 16:24~17:07, 바퀴 안 움직임)
**결론:** 호스트 Humble teleop 을 끄고 센서 컨테이너 `limo_jazzy` + `ts_apps` 로 옮겼다. 호스트 ROS 프로그램 0 개, 팔 토픽·TF 가 한 그래프로 보인다.
바퀴를 실제로 돌리는 시험(5-5 의 `/cmd_vel` 0.05 m/s, safe_move)·라이다 손 시험·재부팅은 **리드 입회로 남겼다.**

### 걸린 시간 (실측)
| 단계 | 시간 | 비고 |
|---|---|---|
| 0 상태 확인 | 약 1분 | 디스크 21 GB, available 2.7 GiB |
| 1 이미지 보내기 (`cat tar.gz \| tailscale ssh ... 'gunzip \| docker load'`) | **13분 06초** (786 s, 1.2 GB, 약 1.5 MB/s) | LIMO 의 이미지 ID `8866a51d` = config 해시. 빌드 로그의 `662c45db` 는 manifest 해시라 같은 이미지 (tar 의 index.json·manifest.json 로 확인) |
| 2 `limo_jazzy/` 보내기 | 4 s | |
| 3 host-stop → create → up → check | 약 26분 | 대부분 아래 문제 풀기 (스크립트 고침 4개 + 통신 범위) |
| 4 5-5 점검 | 약 3분 | |
| 5 ts_apps (만들기·음성·9093·demo check·dry·host-ros) | 약 3분 | 실행기 배포 29884a0 |
| **합계** | **약 43분** | 예상(5·9절) 2시간 40분~4시간보다 짧음: 이미지 빌드를 데스크탑에서 미리 함 |

### 실물에서 고친 것 (`limo_jazzy/docker/limo_jazzy.sh`)
| 증상 | 원인 | 고친 것 |
|---|---|---|
| `host-stop` 이 SIGINT 를 보내도 20 s 동안 그대로 | 감싼 셸 `bash -c "... ros2 launch ..."` 를 골랐다. bash 는 자식이 끝날 때까지 신호를 미룸 | `ros2 launch` 프로세스 자체를 고름 (comm 이 bash 인 것 뺌) |
| `up` 끝에 `limo_jazzy.sh: command not found` | `"$0" status` — `bash limo_jazzy.sh` 처럼 상대 이름이면 PATH 에서 못 찾음 | `bash "$SELF"` (절대 경로) |
| `down` 이 15 s 뒤 SIGTERM, 노드가 그대로 남고 다음 `up` 은 "이미 켜져 있음" | ① `$SRC && setsid ... &` 는 목록 전체가 서브셸로 가서 PID 파일이 그 셸(좀비)을 가리킴 ② PID 1 `sleep infinity` 가 좀비를 안 거둬 `kill -0` 이 계속 성공 ③ `&` 로 뒤에 보낸 프로그램은 SIGINT 가 "무시" 로 물려받아져 launch 가 SIGINT 를 못 받음 | ① 중괄호 안에서 setsid 만 뒤로 ② `docker run --init` (두 컨테이너) ③ `env --default-signal=INT` ④ 프로세스 묶음 전체에 SIGINT → **`down` 5 s, 노드 0 개** |
| 빈 `FASTRTPS_DEFAULT_PROFILES_FILE=` 경고 | — | 값이 있을 때만 넣음 |

### 통신 범위: LOCALHOST → SUBNET (임시)
- **증상:** 처음 설정(도메인 0·fastrtps·UDPv4·`LOCALHOST`, `--network host`)으로는 센서 컨테이너에서 팔 `/ts/arm/status`·`/joint_states` 가 **0 개** (발견은 됨, 데이터만 안 옴).
- **시험 (LIMO, 일회용 컨테이너):** 우리 쪽 `LOCALHOST` 는 팔과도, 우리 컨테이너끼리도(`/odometry/filtered`) 0 개. `--ipc host` + root 일 때만 받음 (uid 1000 은 `--ipc host` 여도 0 개: 팔이 만든 `/dev/shm/fastrtps_*` 가 root 0644).
  우리 쪽 `SUBNET`+UDPv4 는 uid 1000·root 모두 받음. → LOCALHOST 는 같은 컴퓨터 상대에게 공유 메모리로 보내려 하고, `/dev/shm` 이 다른 컨테이너끼리는 안 닿는 것으로 본다 (추정, Fast DDS 소스로 확인 필요). 데스크탑 시험(9-5)은 컨테이너가 없어 이 문제가 안 보였다.
- **실제 팔 쪽 값 (/proc environ, 읽기만):** `arm_daemon` = SUBNET·FASTDDS 변수 없음, `ros2_control_node` = LOCALHOST·FASTDDS 변수 없음, rb9092·손목 노드 = SUBNET+UDPv4.
- **(11/19 당시 임시, 11/23 에 9-5 로 대체됨):** 우리 두 컨테이너 = SUBNET + UDPv4 (`NET_SCOPE=subnet` 기본, Dockerfile ENV 도 SUBNET 으로 — 이미지 0.2 는 LOCALHOST 지만 `-e` 로 덮어씀).
- **위험 (안전 문제):** 도메인 0 + SUBNET 이면 같은 와이파이의 다른 팀 LIMO(도메인 0 기본)와 토픽이 섞인다. **남의 `/cmd_vel` 이 우리 limo_base 로 들어올 수 있다.** 바퀴 시험 전에 리드에게 알림.
- **근본 해결 (계획, 팔 세션과 맞춰서):** LIMO 안의 모든 컨테이너(팔 포함)를 팀 전용 `ROS_DOMAIN_ID` 로 바꾸고, Fast DDS 인터페이스를 lo 로 제한한다.
  lo 제한은 `limo_jazzy/docker/fastdds_localhost_udp.xml` (루프백 UDP 만, `NET_SCOPE=lo`) 로 시험했다: 일회용 컨테이너에서 팔 `/ts/arm/status` 를 받았고 소켓이 127.0.0.1 에만 열렸다. 다만 그 뒤 재시험에서 SUBNET 쪽도 같이 0 개였던 때가 있어 결과가 한 번뿐이다 → **다시 시험 필요.**

### 5-5 점검 결과
| 항목 | 결과 |
|---|---|
| `/scan` | 9.1~10.0 Hz, laser_link, ±110°, 248빔 (`demo check` 는 249) — PASS |
| `/odom` · `/imu` · `/odometry/filtered` | 따로 재면 `/odom` 50.0 Hz (`ros2 topic hz`). `check` 안에서는 22~32 Hz 로 FAIL — 점검기 한 프로세스가 영상까지 받느라 밀리는 것으로 봄. `/imu` 100 Hz, `/odometry/filtered` 30.4~30.8 Hz |
| 카메라 | DaBai DC1 잡힘 (기본 `devices` 방식, privileged 불필요). 깊이 19~22 Hz, 점구름 11~16 Hz, **색 8.6~16 Hz (기준 20 미만, 확인 필요)** — 호스트 때 값은 못 잼. 시작 로그 `Failed to setup devices: unknown error` 한 줄 뒤 정상 연결 |
| TF | `arm_tf:=true` 로 켜면 뿌리 `odom` 1개 (link1·end_effector_link 포함). 끄면 팔은 `world` 뿌리로 따로. **지금 `arm_tf:=true` 로 켜 둠** (높이 0.06 m 는 시뮬 추정) |
| 팔 | `/ts/arm/*` 10개 보임, `/ts/arm/status` 5.0 Hz, `/joint_states` 에 joint1..5·gripper, 바퀴 관절 안 섞임 |
| 9091 / 9092 / 9093 | 9091 = 센서 컨테이너, 9092 그대로, 9093 웹소켓 101 OK (구독 시험: `/odometry/filtered` 옴, `/ts/arm/status`·`/joint_states` 안 옴) |
| 라이다 방향 | 호스트 teleop 때 잡아 둔 스캔(`~/limo_port_1119/host_scan.txt`)과 비교: 같은 순서 상관 +0.60, 뒤집은 순서 −0.62 → 호스트와 같은 방향(거울상 아님)으로 보임. 장면이 달라져 약한 근거 → **손 시험은 나중 (리드)** |
| 부하 | CPU 6코어 평균 약 30%, 컨테이너 `limo_jazzy` 59~65% (한 코어 기준)·417 MiB, `ts_apps` 210 MiB. available 2.8~3.1 GiB, swap 584 MB |
| down/up | 고친 뒤 `down` 5 s, 노드 0 개 |
| 라이다 로그 | 시작 때 `Checksum error` 10줄쯤 뒤 정상 (YDLIDAR 시작 때 흔함, 주기 정상) |

### ts_apps
- 소리: 카드는 USB PnP Audio Device 하나 (`GeneralPlus` 없음 → 경고 후 `plughw:0,0` 하나로 준비). 재생 시험은 안 함 (리드 입회).
- 실행기: `deploy_demo.sh` 로 29884a0 (Jazzy 변경이 이미 들어 있어 임시 patch 불필요). 예전 판 백업 `~/ts_demo_ef7e1c1_backup_1119`.
- `demo check`: 자세·스캔 249빔·깊이 640×480·팔 상태 받음, 코드 0. `demo dry --items plate`: 끝까지 돌고 코드 1 (바퀴가 안 움직이니 식기함 줄 맞추기 실패 — 데스크탑과 같음), abort 0, `/cmd_vel` 안 보냄.
- `host-ros`: **PASS 호스트 ROS 프로그램 0 개.**

### 리드가 할 것
1. 바퀴 띄우고 `/cmd_vel` 0.05 m/s 1 s → `limo_jazzy.sh move turn 30`, `move drive 0.1 0.05` (그 전에 위 SUBNET 위험 확인)
2. 라이다 손 시험 (앞·왼쪽)
3. 재부팅 → `limo_boot.sh` 끝의 `boot` 가 센서 → ts_apps → 음성 → 9093 순서로 켜는지 (호스트 teleop 자동 시작 없음 확인됨)
4. 색 영상 주기 (20 Hz 미만) 판단, 소리 재생 1번

## 12. rosbridge 9091 허용 목록, 팀 전용 도메인 준비 (2026-11-19 저녁)
### 12-1. 9091 보내기 허용 목록 (적용함)
**결론:** 9091 은 이제 우리 명령 토픽만 보낼 수 있고 받기는 그대로 넓다. `/cmd_vel`·`/ts/arm/*`·서비스·액션·파라미터는 막힌다.
- rosbridge_server 2.7.1 (이미지 안 판) 은 보내기·받기를 **따로** 제한한다: `topics_pub_glob` (publish·advertise 검사, `rosbridge_library/capabilities/publish.py`·`advertise.py`), `topics_sub_glob` (`subscribe.py`). 옛 `topics_glob` 에 값이 있으면 두 목록에 합쳐지므로 비운다 (`rosbridge_websocket` 의 glob 합치기 코드). 빈 값은 "검사 안 함", `"[]"` 는 "모두 막음".
- 기준 파일 하나: `limo_jazzy/limo_jazzy_bringup/config/rosbridge_9091.yaml`
  - 보내기: `/ts/nav/goal`, `/ts/order`, `/ts/demo/stop`, `/ts/demo/assign`, `/ts/say`
  - 받기: 제한 없음 (RViz 중계 `~/limo_viz/limo_relay.py` 가 `/scan`·`/odometry/filtered`·`/tf`·`/tf_static`·`/robot_description`·`/plan`·압축 영상을 받음)
  - 서비스·액션·파라미터: 아무것과도 안 맞는 이름 하나 = 모두 막음. rosapi 노드는 더 켜지 않는다 (서비스를 막아서 쓸 데가 없음)
- 켜는 방법: `limo_jazzy.sh up` 이 launch 를 `rosbridge:=false` 로 켜고, `rb-up` 이 yaml 을 컨테이너에 넣어 rosbridge 를 따로 켠다 (`rb-down`·`rb-log`). 그래서 **허용 목록을 바꿔도 이미지를 다시 빌드할 필요가 없고 9091 만 다시 켜면 된다.** launch 의 `rosbridge:=true` 도 같은 yaml 을 읽는다 (다음 이미지부터).
- 실물 확인 (LIMO, 20:17): 바꾸는 동안 9091 이 끊긴 시간 3.7 s (실행기 안 돌 때). 웹소켓으로 `/cmd_vel`·아무 이름 advertise → `No match found for topic, cancelling advertisement` 로 거부, `/ts/demo/stop` 은 통과, `/odometry/filtered`·`/scan`·`/tf`·`/tf_static`·압축 영상 구독은 4 s 동안 19~20 개씩 받음, 서비스 호출은 안 됨. `/cmd_vel` 을 보내는 쪽은 그대로 0 개 (실제 publish 는 안 함).
- 9092 (팔) 는 그대로.

### 12-2. 팀 전용 도메인 (준비만, 전환은 팔 세션과 같은 날)
**우리 쪽 (끝남):** 두 컨테이너의 도메인은 `~/limo_jazzy/limo_jazzy.env` 의 `TS_ROS_DOMAIN_ID` 한 줄 (기본 0). `limo_jazzy.sh` 의 모든 `docker run`·`docker exec` 에 들어간다. 호스트 셸의 `ROS_DOMAIN_ID` 는 일부러 안 읽는다 (데스크탑 시험도 `TS_ROS_DOMAIN_ID=61` 처럼 준다).
바꾸는 날: env 고침 → `limo_jazzy.sh down; up` → `apps-remove; apps-create; voice-up; app-bridge-up` (컨테이너를 다시 만들 필요는 없지만 이미 켠 프로세스는 옛 도메인이라 다시 켬).

**팔 쪽에서 바꿔야 할 곳 (읽기만 해서 찾음, 11-19):**
| 곳 | 지금 | 바꿀 것 |
|---|---|---|
| `~/ts_sim/scripts/limo_boot.sh` 46행 팔 드라이버 `docker exec -d $DISC open_manipulator ... omx_f_follower_ai.launch.py` | 도메인을 안 줌 → 기본 0 | `-e ROS_DOMAIN_ID=<번호>` 를 더함 (이게 뿌리: 데몬·rb9092 가 드라이버 값을 복사) |
| `open_manipulator:/root/ts_sim/scripts/arm_daemon.sh` 31행 | 드라이버 프로세스의 `ROS_DOMAIN_ID` 를 복사 | 고칠 것 없음 (드라이버를 따라감) |
| `limo_boot.sh` 56~58행 rb9092 | 드라이버 환경에서 `RB_DOMAIN` 을 읽어 넘김 (없으면 0) | 고칠 것 없음 (드라이버를 따라감) |
| `physical_ai_server:/root/rb9092.sh` 25행 | `ROS_DOMAIN_ID=${RB_DOMAIN:-${ROS_DOMAIN_ID:-0}}` | 고칠 것 없음 |
| `physical_ai_server:/root/ts_vision/scripts/wrist_vision.sh` 15행 | `ROS_DOMAIN_ID=${RB_DOMAIN:-0}` — `limo_boot.sh` 63행이 `RB_DOMAIN` 을 **안 넘김** | 63행에 `-e RB_DOMAIN=${dom:-0}` 를 더함 (안 그러면 손목 노드만 0 에 남음) |
| `open_manipulator:/root/.bashrc` 106~107행 | `ROS_DOMAIN_ID=30`, `RMW_IMPLEMENTATION=rmw_zenoh_cpp` (ROBOTIS 기본값. `docker exec` 비대화형은 안 읽어서 지금은 영향 없음) | 사람이 컨테이너에 들어가 `ros2` 를 칠 때 30·zenoh 가 되므로 같은 번호·fastrtps 로 맞추거나 지움 |
| `physical_ai_server:/root/.bashrc` 109~110행 | `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0` | 같은 번호로 |
| 두 컨테이너의 `docker inspect` Env | `ROS_DOMAIN_ID` 없음 | 고칠 것 없음 |
| `~/ts_sim/scripts/check_*.sh`·`limo_arm.sh`·`deploy_arm_daemon.sh`·`check_arm_daemon.py`·`check_taught_pick.py` | `ROS_DOMAIN_ID` 가 들어 있음 (`grep -l` 결과) | 팔 세션이 하나씩 확인 |
| 데스크탑 쪽 | `~/limo_viz` 중계는 rosbridge(TCP)라 무관. BT·MCP 가 DDS 로 LIMO 에 붙는 곳이 있으면 같이 | 확인 필요 |

**번호 후보:** ROS 2 문서는 Linux 에서 0~101 (과 215~232) 을 쓰라고 한다 (그 위는 OS 임시 포트와 겹침, [About-Domain-ID.rst](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Domain-ID.rst)).
피할 것: 0 (기본값, 다른 팀 LIMO), 30 (ROBOTIS 기본, 위 `.bashrc` — OMX 쓰는 다른 팀이 같은 이미지를 쓰면 30), 1·7·10·42 같은 흔한 값, 우리 데스크탑 시험·중계가 쓰는 38·61·77.
→ **1순위 53, 2순위 47** (둘 다 0~101 안이고 위 목록과 안 겹침). 같은 수업 다른 팀이 쓰는 번호는 확인 필요 (수업 공지·조교에게 물어보기).
이 번호를 쓰면 같은 와이파이의 다른 LIMO 와 섞이지 않으므로, 11절의 SUBNET 임시 설정의 안전 문제(남의 `/cmd_vel`)도 같이 풀린다. lo 제한(`NET_SCOPE=lo`)은 그다음에 더한다.

## 13. 표준 Nav2 상시 실행, 데스크탑 직접 연결, 9093 허용 목록 yaml (2026-11-19 밤)

결론: 부팅 순서를 **센서(arm_tf:=true) → 위치 추정(ts_localizer + ts_nav_bridge) → Nav2 → 음성 → 앱 rosbridge 9093** 로 바꿨다.
그래서 실행기가 꺼져 있어도 RViz 의 Nav2 기능이 그대로 된다. 구조와 근거는 실행기 저장소 `docs/setup/limo_demo_nav2.md` '표준 Nav2 구조'(브랜치 `feature/limo-std-nav2`)에 있다.

### 13-1. 바뀐 것 (이 저장소)
- `limo_jazzy.sh`: `loc-up|loc-down|loc-log`, `nav2-up|nav2-down|nav2-log` 를 새로 넣었다. `boot` 순서도 바꿨다. `TS_STATIC_PEERS` 는 데스크탑 Tailscale IP 로, `TS_DESKTOP_DDS=1` 일 때만 우리 컨테이너 모든 프로세스에 `ROS_STATIC_PEERS` 로 들어간다 (11/23 부터 기본은 안 넣음, 9-5).
  `BOOT_UP_ARGS` 의 기본값은 `arm_tf:=true` 다.
- 팔 TF: 재부팅하면 센서가 `arm_tf` 없이 떠서 팔 TF 가 'world' 뿌리로 따로 떨어졌다. 그래서 boot 기본을 `arm_tf:=true` 로 하고, launch 기본값도 true 로 바꿨다 (다음 이미지부터).
  **팔 높이 `arm_z` 0.06 m 는 시뮬레이션 추정값이라 확인 필요** (실물 줄자).
- 9091 보내기 허용 목록에 `/goal_pose`(Nav2 목표)·`/initialpose`(위치 맞추기)를 더했다. `/ts/nav/goal` 은 예비로 남겼다.
- 9093: 허용 목록을 `apps/rosbridge_app.yaml` 하나로 뺐다. `app-bridge-up` 이 그 파일을 컨테이너에 넣어 `--params-file` 로 켠다. 그래서 이미지를 다시 빌드하지 않고 `app-bridge-down` → `app-bridge-up` 만으로 바뀐다.
  받기 목록에는 `/ts/demo/markers`, `/plan`, `/ts/arm/object_markers`, `/ts/localizer/map_to_odom` 을 더했다. 보내기 목록은 그대로다. `/tf`·`/tf_static` 은 넣지 않았다 (와이파이·JSON 부담).

### 13-2. 배포 순서 (LIMO, 하나로 묶어서. 끊기면 되돌림)
시작 조건: 실행기가 안 돌 때 (앱 연결이 몇 초 끊긴다). 바퀴는 움직이지 않는다.

1. 백업: `ssh wego@LIMO 'cd ~ && tar czf ~/backup_std_nav2_$(date +%m%d_%H%M).tgz limo_jazzy/docker limo_jazzy/apps limo_jazzy/limo_jazzy_bringup/config limo_jazzy/limo_jazzy.env ts_demo/scripts ts_demo/nav2 ts_demo/config'`
2. 코드 넣기
   - 데스크탑 `rpt-demo` `feature/limo-std-nav2` 에서 `bash table_setting_ws/src/ts_demo/scripts/deploy_demo.sh` 를 실행한다 (~/ts_demo).
   - 이 저장소의 `docker/limo_jazzy.sh`, `limo_jazzy_bringup/config/rosbridge_9091.yaml`, `apps/rosbridge_app.yaml`, `apps/rosbridge_app.launch.py` 를 `~/limo_jazzy/` 같은 자리에 복사한다.
3. (선택, 11/23 부터) 데스크탑 RViz 를 DDS 로 직접 붙일 때만 `~/limo_jazzy/limo_jazzy.env` 에 `TS_DESKTOP_DDS=1` 과 `TS_STATIC_PEERS=<데스크탑 Tailscale IP>` 를 넣는다. 기본은 루프백 전용 (9-5).
4. 우리 프로세스만 PID 로 끈다 (팔 컨테이너는 그대로).
   - `demo stop` (goto 등 실행기), 손으로 켠 Nav2 (`/tmp/ts_nav2.pid` 또는 그 launch PID 묶음)
   - `app-bridge-down`, `voice-down`, `down` (센서와 9091)
5. `BOOT_SETTLE_S=0 bash ~/limo_jazzy/docker/limo_jazzy.sh boot`: 재부팅 없이 부팅 순서를 그대로 확인한다.
6. 확인
   - `loc-log`: 'ts_localizer: map->odom 20 Hz' 와 '시작: ... 출발 자리'
   - `nav2-log`: 'Managed nodes are active'
   - `check`: 토픽과 9093
   - 데스크탑 `source ~/limo_viz/env.sh && ros2 topic hz /tf`
7. 되돌리기 (어느 단계에서든 실패하면)
   - 우리 프로세스를 4번처럼 끈다.
   - `tar xzf ~/backup_std_nav2_*.tgz -C ~`
   - `BOOT_SETTLE_S=0 bash ~/limo_jazzy/docker/limo_jazzy.sh boot` (이전 판 순서 = 센서 → 음성 → 앱). 이전 판의 Nav2·goto 는 손으로 켠다 (`demo goto`, `ros2 launch ~/ts_demo/nav2/nav2_demo.launch.py`).
- 연결이 끊겨도 LIMO 가 다시 켜지면(재부팅·배터리 교체) `boot` 는 그때 `~/limo_jazzy` 에 있는 판으로 켠다. 그래서 2번을 반쯤 하다 끊기면 7번으로 되돌린 뒤 다시 한다.

### 13-3. 데스크탑 직접 연결
- `bash ~/limo_viz/start.sh` 가 직접 연결이다. `start.sh relay` 는 예비 9091 중계다.
  설정 원본은 실행기 저장소 `ts_demo/nav2/rviz/`(`limo_nav2.rviz`, `fastdds_desktop_peers.xml`)에 있다.
- 왜 XML 이 필요한가: Fast DDS 는 포트 없는 초기 피어에는 participant ID 0~3 (기본 `maxInitialPeersRange` 4)에만 알린다. 그래서 고정 피어만 주면 LIMO 의 먼저 뜬 4 개만 보였다 (11/19 실측).

### 13-4. 실물 적용 결과 (11/19 20:50~20:58, 바퀴 안 움직임)
- 백업 `~/backup_std_nav2_1119_2050.tgz` 를 만들고 13-2 순서대로 넣었다. `BOOT_SETTLE_S=0 boot` 는 20:51:28 에 시작해 20:52:11 에 끝났다 (43 s).
  - 센서(arm_tf:=true, 9091 새 허용 목록) → ts_localizer·ts_nav_bridge → Nav2 'Managed nodes are active' → 음성 → 9093 순서였다.
  - 음성은 'GeneralPlus' 카드를 못 찾아 plughw:0,0 으로 켜졌다. 이번 변경과 상관없지만 확인 필요.
- TF 는 map→base_link→world→link5(팔)이 한 나무로 이어진다. 데스크탑에서 확인했다.
- 0 m 목표 (데스크탑에서 `/goal_pose`, 지금 자리, ts_nav_bridge 문을 닫은 채): 받음(상태 2) +0.08 s, 길 2 점 +0.09 s, 'Reached the goal!' + 'Goal succeeded'(상태 4) +0.12 s.
  /cmd_vel 은 0 개였다. 25 s 동안 `Extrapolation` 0 번.
- 9093 `/rosbridge_app` 파라미터를 읽어 확인했다: 받기 9 개(새 4 개 포함), 보내기 3 개(그대로).
- 부하 (팔 YOLO·카메라 포함 전부 켠 상태, `load 5`): CPU 6 코어 각 62~75 %, RAM 4.3/7.6 GB 사용, 가용 3.0 GB.
  - ts_apps 93 % CPU·419 MB: Nav2 컨테이너 47 %·129 MB, ts_nav_bridge 24 %·164 MB, ts_localizer 18 %·175 MB, 음성·9093
  - limo_jazzy 152 %·520 MB
- 데스크탑 직접 연결 (도메인 53, 고정 피어 + maxInitialPeersRange 64): 노드 51 개, 토픽 161 개가 보인다.
  - Tailscale 이 직접 연결이 안 되고 DERP(tok) 중계다 (`tailscale ping` 70 ms).
  - 카메라 없이: /odometry/filtered 30 Hz·지연 중앙 0.05 s, /scan 10 Hz·0.14 s, map→odom 20 Hz.
  - 압축 영상을 같이 받으면 모두 1.1~1.5 s 로 밀리고 /scan 이 2.5 Hz 로 떨어진다. 그래서 RViz 의 몸통 카메라는 기본으로 꺼 두었다.

## 파일
| 경로 | 내용 |
|---|---|
| `limo_jazzy/limo_jazzy_bringup/` | ROS 패키지: launch, `config/ekf.yaml`, `config/ydlidar_limo.yaml`, LIMO URDF |
| `limo_jazzy/docker/Dockerfile`, `build_image.sh` | 이미지 (ros:jazzy-ros-base + apt + 고정 커밋 소스 + 패치 + colcon) |
| `limo_jazzy/docker/limo_jazzy.repos`, `fetch_sources.py`, `patches/` | 소스 고정 커밋, 얕게 받기, 패치 2개 |
| `limo_jazzy/docker/limo_jazzy.sh` | 호스트 상태·끄기, 센서 컨테이너 만들기(장치 넘기기)·켜기·끄기·점검·지우기, `ts_apps` (실행기·safe_move·음성), `host-ros`·`ros-env`·`load`·`boot` |
| `limo_jazzy/tools/capture_host_reference.sh` | LIMO 호스트 원본 읽기만 해서 모으기 |
| `limo_jazzy/tools/check_limo_topics.py` | 주기·frame·scan 각도·TF 나무 점검 (PASS/FAIL) |
| `limo_jazzy/tools/fake_limo_mcu.py` | 데스크탑용 가짜 LIMO 하판 (직렬 규약 흉내) |
| `limo_jazzy/tools/fake_sensors.py` | 데스크탑용 가짜 라이다·깊이·색 카메라 (odom 평면의 벽·직사각형 윤곽) |
| `limo_jazzy/apps/safe_move.py` | 안전 이동 (닫힌 고리 회전·직진 + 장애물 정지), Jazzy 판. 예전 LIMO `~/ts_sense/safe_move.py` |
| `limo_jazzy/apps/patches/ts_demo_jazzy.patch` | 실행기 Jazzy 변경 (컨텍스트 하나, 종료 abort, demo.sh) — demo 브랜치에 넣을 것 (9-3) |

데스크탑에서 다시 시험: `~/limo_jazzy_ws` 에서 `source /opt/ros/jazzy/setup.bash; source deps_env.sh; source install/setup.bash`,
`python3 limo_jazzy/tools/fake_limo_mcu.py /tmp/ttyLIMO_FAKE &` → `ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=../tmp/ttyLIMO_FAKE lidar:=false camera:=false` → `python3 limo_jazzy/tools/check_limo_topics.py 8`.
