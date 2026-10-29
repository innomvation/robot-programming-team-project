# 외부 저장소 패치

교수님 저장소를 공개 포크하지 않고, 우리가 고친 부분만 패치 파일로 보관한다.

## webots_ros2_limo-jazzy.patch — Webots LIMO를 ROS 2 Jazzy에서 쓰기
원본 `inmo-jang/webots_ros2_limo`(Humble 기준)를 Jazzy에서 돌리기 위한 수정 (파일 5개).
- cmd_vel을 TwistStamped로 (Jazzy Nav2 기본값)
- Nav2 플러그인 이름 `/` → `::`
- Jazzy Nav2 노드 구성

```bash
mkdir -p ~/limo_ws/src && cd ~/limo_ws/src
git clone https://github.com/inmo-jang/webots_ros2_limo.git
cd webots_ros2_limo
git switch -c jazzy 68d4fc0      # 패치를 만든 기준 커밋
git am <이 저장소>/table_setting_ws/patches/webots_ros2_limo-jazzy.patch
cd ~/limo_ws && colcon build --packages-select webots_ros2_limo
```
Humble(노트북)에서는 패치 없이 원본을 그대로 쓴다. 맵(`.wbt`)은 두 버전에서 같이 쓸 수 있다.

## webots_ros2_driver-wait-15s.patch — (필요할 때만)
`webots_ros2_driver`가 다른 노드의 파라미터 서비스를 1초만 기다리다 실패하는 경우가 있어 15초로 늘린 한 줄 수정.
`inmo-jang/webots_ros2` 체크아웃에서 `git apply`로 적용한다. 데스크탑(Jazzy)에서만 쓴 것이고 다른 PC에서 필요한지는 확인 필요.
