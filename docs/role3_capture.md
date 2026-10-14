# 3번 사진: capture_service / CaptureImage

사진을 찍는 ROS 2 Service 노드와, 그 서비스를 부르는 BT Action 노드 `CaptureImage`를 추가한다. 이름은 [TEAM_ROLES.md](../TEAM_ROLES.md) 표를 따른다.

## 구성

| 항목 | 값 |
|---|---|
| 패키지 / 노드 | `capture_service` / `capture_image_server` |
| 구독 토픽 | `/TurtleBot3Burger/front_camera/image_color` (`sensor_msgs/Image`, Webots는 `bgra8`) |
| 서비스 | `/capture_image` (`std_srvs/srv/Trigger`) |
| 저장 | `~/bt_captures/capture_YYYYMMDD_HHMMSS.png` |
| BT 노드 | `scenarios/tb3_capture/bt_nodes.py`의 `CaptureImage` |

## capture_image_server

- 카메라 이미지를 계속 받아 두고, 요청이 오면 가장 최근 이미지를 PNG로 저장한다.
- 응답: `success=True`면 `message`에 저장한 파일 경로, `False`면 실패 이유.
- 실패하는 경우: 아직 받은 이미지가 없음, 마지막 이미지가 2초보다 오래됨(카메라 멈춤), 변환·저장 실패.
- 같은 초에 두 번 찍으면 덮어쓰지 않고 `_1`, `_2`를 붙인다.
- 파라미터: `image_topic`, `save_dir` (기본 `~/bt_captures`), `max_image_age_sec` (기본 2.0, 0 이하면 검사 안 함).

## CaptureImage

| 경우 | BT 상태 |
|---|---|
| 서비스 준비 대기, 응답 대기 | RUNNING |
| 응답 `success=True` | SUCCESS |
| 응답 `success=False` | FAILURE |
| 서비스가 10초 동안 없음 | FAILURE |
| 요청 후 5초 동안 응답 없음 | FAILURE |
| 서비스 호출 예외 | FAILURE |

- 한 번 실행에 요청을 한 번만 보낸다. RUNNING 동안 다시 보내지 않는다.
- 타임아웃은 벽시계 초(`time.monotonic`)를 쓴다. 서비스는 취소할 수 없으므로 타임아웃이나 `halt()` 뒤에 늦게 온 응답은 무시한다.
- Blackboard는 읽거나 쓰지 않는다.

## 실행과 확인

```bash
# 빌드 (ROS 2 워크스페이스의 src에 이 저장소의 capture_service를 두거나 --base-paths로 지정)
colcon build --packages-select capture_service
source install/local_setup.bash

# Webots TurtleBot3를 띄운 상태에서
ros2 run capture_service capture_image_server
ros2 service call /capture_image std_srvs/srv/Trigger
ls ~/bt_captures

# CaptureImage 단위 테스트
export PYTHONPATH="$HOME/py_bt_ros:$PYTHONPATH"
python3 -m unittest tests/test_capture_image.py
```
