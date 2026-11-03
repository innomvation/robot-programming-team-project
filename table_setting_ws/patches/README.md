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

## webots_ros2_limo-table-setting-map.patch — 시연 식당 맵 (유하민)
`webots_ros2_limo`에 시연 배치 월드와 지도 장애물 도구를 더한다 (원본 `68d4fc0` 기준, Jazzy 패치 위에도 적용됨).
- `worlds/table_setting_demo.wbt`: 방 2.2×4.2 m, 오른쪽 벽에 낮은 식탁 3개(80×60, 높이 10.5 cm), 왼쪽 벽에 식기함(60×40×5 cm, 위가 열린 통) + 수저통 4개(2.4×2.4×5 cm, 팀 시뮬과 같음)에 세워 꽂은 젓가락 4개(0.6×0.6×21 cm), 바닥 테이프 A·B·출발. 의자는 당분간 없음
- `add_map_obstacles` + `resource/table_setting_demo_obstacles.yaml`: 라이다보다 낮은 식탁·식기함을 저장한 SLAM 지도에 장애물로 그려 넣는다 (Nav2용)

```bash
cd ~/limo_ws/src/webots_ros2_limo        # 위 Jazzy 패치를 적용한 체크아웃 (Humble은 원본 그대로)
git am <이 저장소>/table_setting_ws/patches/webots_ros2_limo-table-setting-map.patch
cd ~/limo_ws && colcon build --packages-select webots_ros2_limo
ros2 launch webots_ros2_limo robot_launch.py world:=table_setting_demo.wbt
```

## webots_ros2_driver-wait-15s.patch — (필요할 때만)
`webots_ros2_driver`가 다른 노드의 파라미터 서비스를 1초만 기다리다 실패하는 경우가 있어 15초로 늘린 한 줄 수정.
`inmo-jang/webots_ros2` 체크아웃에서 `git apply`로 적용한다. 데스크탑(Jazzy)에서만 쓴 것이고 다른 PC에서 필요한지는 확인 필요.
