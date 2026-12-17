# 시뮬 설치 (Webots LIMO + OMX-F, 처음 한 번)

> 이 내용은 원래 저장소 첫 화면 `README.md`의 "시뮬 설치" 절이었다. 첫 화면을 짧게 하려고 2026-11-16에 이 파일로 옮겼다. 명령은 한 글자도 바꾸지 않았고, 링크 경로만 이 위치에 맞게 고쳤다.

`table_setting_ws/src/ts_webots_sim`을 돌리기 위한 설치 순서. **권혁신 데스크탑(Ubuntu 24.04 + ROS 2 Jazzy)에서 쓴 방법 그대로**이고, 다른 PC에서 처음부터 따라 해 본 적은 아직 없다. 막히면 이 문서를 PR로 고친다.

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

**4. webots_ros2_limo (Jazzy 패치 적용)**: 자세한 설명은 [table_setting_ws/patches/README.md](../../table_setting_ws/patches/README.md).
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
`joint_state_broadcaster`, `diffdrive_controller`, `arm_controller`, `gripper_controller`가 모두 `active`면 된다. 집기·2자리 세팅 같은 실험 스크립트는 [ts_webots_sim/README.md](../../table_setting_ws/src/ts_webots_sim/README.md)에 있다.
