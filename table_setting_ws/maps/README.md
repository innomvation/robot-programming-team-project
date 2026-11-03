# 시연 식당 맵 지도 (Webots `table_setting_demo.wbt`)

| 파일 | 내용 |
|---|---|
| `table_setting_demo.yaml` / `.pgm` | SLAM 원본 지도 (cartographer). 방 벽과 원통 수저통만 보인다. 식탁(10.5 cm)과 식기함 벽(5 cm)은 라이다(11.1 cm)보다 낮아서 안 보인다 |
| `table_setting_demo_nav.yaml` / `.pgm` | Nav2용. 원본 지도에 `add_map_obstacles`로 식탁 3개와 식기함을 장애물로 그려 넣었다 |

- 0.05 m/칸, 98×58칸. 지도 좌표 = 출발 테이프에서 식탁 1을 보는 LIMO 자세 (x 앞, y 왼쪽)
- 만든 날: 2026-11-03 (의자 없음, 원통 수저통 지름 15 × 높이 20 cm). 월드를 바꾸면 다시 만든다

## 사용
```bash
ros2 launch webots_ros2_limo robot_launch.py world:=table_setting_demo.wbt nav:=true \
    map:=$(pwd)/table_setting_ws/maps/table_setting_demo_nav.yaml
```

## 다시 만드는 법
1. `ros2 launch webots_ros2_limo robot_launch.py world:=table_setting_demo.wbt slam:=true`
2. 출발 테이프에서 통로 가운데로 식탁 1 쪽 끝까지 3 m 갔다가 돌아온다 (`/cmd_vel`, 0.15 m/s)
3. `ros2 run nav2_map_server map_saver_cli -f table_setting_demo --ros-args -p use_sim_time:=true`
4. `ros2 run webots_ros2_limo add_map_obstacles --map table_setting_demo.yaml --obstacles $(ros2 pkg prefix webots_ros2_limo)/share/webots_ros2_limo/resource/table_setting_demo_obstacles.yaml --out table_setting_demo_nav`
