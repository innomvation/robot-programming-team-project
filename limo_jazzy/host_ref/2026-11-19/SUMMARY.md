# LIMO 호스트 기준값 (2026-11-19 09:54, 읽기만, wego teleop 은 꺼진 상태 → 토픽·주기·param dump 없음)
원본 출력: report.txt, files/cfg*.txt. 원본 설정 파일: files/ 아래.

| 절차서 항목 | 값 | 출처 |
|---|---|---|
| 바퀴 직렬 | `port_name=ttylimo` (udev: ttyTHS1 io_type 3 -> /dev/ttylimo, 현재 -> ttyTHS1), 소스 기본 ttyTHS1, 보레이트 B460800 | limo_base.launch.py, limo-usb.rules, limo_driver.cpp:82 |
| limo_base 파라미터 | namespace `limo`, odom_frame=odom, base_frame=base_link, odom_topic_name=odom, pub_odom_tf=False, control_rate=50 | limo_base.launch.py |
| 라이다 포트 | `/dev/ydlidar` (-> ttyUSB0, CP210x 10c4:ea60, by-id usb-Silicon_Labs_CP2102_..._0001-if00-port0) | ydlidar.yaml, ydlidar.rules |
| 라이다 설정 | baudrate 230400, lidar_type 1, device_type 0, sample_rate 4, isSingleChannel false, intensity true, support_motor_dtr true, **reversion false, inverted true**, angle -110..+110, range 0.01..64, frequency 10, frame laser_link, fixed_resolution false, invalid_range_is_inf false, auto_reconnect true, abnormal_check_count 4, ignore_array "" | ydlidar.yaml (src=install 같음) |
| 빔 수 | 못 읽음(드라이버 꺼짐 → /scan 없음). sample_rate 4 kHz / 10 Hz 로 계산하면 약 400/회전, ±110° 구간 약 245 (추정, 실측 아님) | - |
| EKF | `ekf_filter_node_odom`(이름 주의, 우리 launch 는 ekf_filter_node 로 되어 있음), 30 Hz, two_d_mode, world=odom, odom0=odom(x,y,yaw,vx,vy,vyaw; differential, relative), imu0=imu(yaw, ax,ay,az? -> config [F,F,F, F,F,T, F,F,F, T,T,T, T,T,F] = yaw, vroll/vpitch/vyaw, ax, ay; relative; remove gravity) | files/robot_localization/params/limo_ekf.yaml (전문) |
| 카메라 launch | `orbbec_camera astra_stereo_u3.launch.py` **인자 없음(전부 기본)**: 640x480@30 MJPG color, 640x400@30 Y11 depth, depth_registration=false, point cloud on, camera_name=camera. USB 2bc5:0557 Dabai DC1 + 2bc5:0657 depth | teleop_launch.py, astra_stereo_u3.launch.py |
| 카메라 받침 TF | base_link->camera_mount (0.2, 0.1, 0.06, rpy 0) ; camera_mount->camera_rotate (0,0,0, pitch=degree 기본 0.0) ; camera_rotate->camera_link (0.03, -0.05, 0, rpy 0). 노드 이름 base_link_to_camera_mount / camera_mount_to_roate / rotate_to_camera_link | camera_tilt_launch.py |
| 라이다 URDF 위치 | base_link->laser xyz 0.103 0 -0.034 (limo_four_diff.xacro), imu 0 0 -0.1 | files/limo_four_diff.xacro |
| teleop_launch 구성 | load_urdf, camera_tilt(degree), limo_base, orbbec astra_stereo_u3, ydlidar, limo_ekf_launch, (viz 면 rviz) | teleop_launch.py |
| 자동 시작 | crontab @reboot 2개: (1) +20s `wrist_cam_keep.sh` (30초마다 v4l2 노출·60Hz 재적용, open_manipulator 컨테이너 안에서), (2) +40s `ts_sim/scripts/limo_boot.sh` (팔 zenoh/드라이버/데몬/rosbridge 9092/손목 YOLO 켠 뒤 `~/limo_jazzy/docker/limo_jazzy.sh boot`; 그 파일 지금 **없음** -> "없음" 로그만 내고 넘어감; `~/ts_noauto` 파일로 막을 수 있음). systemd/rc.local/~/.config/autostart 에 ROS·wego 항목 없음. docker.service 만 enabled. 대시보드 '센서활성화' 는 autostart 아님 (사용자가 눌러야 `limo_bringup_without_tf.sh` = teleop_launch 실행; deb: ~/limo_ros2_start_shortcut/limo-dashboard_1.0.0_arm64.deb). ~/.bashrc 가 humble+wego_ws source, ROS_LOCALHOST_ONLY=1 | crontab -l 등 |
| 소리 | USB PnP Audio Device (0c76:161f) = ALSA card 0 (`/dev/snd/by-id/usb-0c76_USB_PnP_Audio_Device-00 -> controlC0`), 재생 card0 device0. 다른 카드: card1 HDA(HDMI), card2 APE. 컨테이너는 /dev/snd + audio gid 29 (wego 는 audio 그룹). pipewire+pulseaudio 사용자 서비스 켜져 있음 (카드 점유 가능성 주의) | aplay -l |
| USB by-id (serial) | OpenRB-150(팔) usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00 -> ttyACM0 ; CP2102(라이다) -> ttyUSB0 | /dev/serial/by-id |
| v4l by-id | Dabai_DC1_CC1V45200NJ index0/1 -> video0/1 ; **손목 USB_2.0_Camera_SN0001** index0/1 -> video2/3 (이번 부팅: 손목=video2, 11/18 은 video0 이었음, 번호 바뀜) ; 또 Microdia Webcam Vitade AF 가 USB 에 있음(video 장치 안 보임) | /dev/v4l/by-id |
| 메모리 | free: total 7.4 GiB (Orin NX 8GB), used 3.1, available 4.1 ; swap 3.7 GiB, 0 사용. tegrastats RAM 3350~3416/7620MB (팔 컨테이너 3개 + 손목 YOLO 노드 켜진 상태, GPU 0%, 온도 tj 44C) | free, tegrastats |
| 디스크 | / 116G 중 88G 사용, **22G 여유 (81%)**. docker 이미지 3개 22.67GB (physical-ai-server 17.5GB, open-manipulator 5.14GB, manager 69.5MB), 컨테이너 4.76GB | df, docker system df |
| OS | JetPack R36.4.7, Ubuntu 22.04.5, kernel 5.15.148-tegra, 6 코어 | |
| 호스트 ROS | humble apt: navigation2, teleop-twist-joy/keyboard 만 (robot_localization·orbbec·ydlidar 는 wego_ws 소스 빌드). wego_ws/src: OrbbecSDK_ROS2(0b2b33d 2025-11-03), navigation2(c8c8aba2 2025-10-20), limo_ros2, robot_localization, ydlidar_ros2_driver, wego 등 | |

미확인(켜져 있어야 함): /scan 빔 수·실제 주기, 노드 이름·param dump, TF 그림, 토픽 QoS, camera_info. 필요하면 teleop 켠 뒤 재수집.
스크립트 capture_host_reference.sh 는 그대로 안 돌림(LIMO 에 폴더 쓰기, 팔 컨테이너 docker exec, 이미지 토픽 hz 구독, view_frames 가 있어서).
