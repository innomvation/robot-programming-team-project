# ts_perception — 카메라 인식 (YOLO)

> **요약:** 카메라 영상에서 물체를 찾는 YOLO 노드를 모으는 곳이다. `dev`에는 지금 의자·식탁을 찾는 노드 하나만 있다.
> 접시·종이컵·젓가락 탐지는 아직 열린 PR에 있고, 식기의 3D 위치를 알려 주는 찾기 서버(`/ts/find_object`)는 아직 없다.
> 담당: 김정후 (11/8 분담 "팔 + 눈").

## 무엇을 하는 패키지인가

YOLO(사진 속 물체 위치에 사각형을 그려 주는 딥러닝 탐지 모델)로 카메라 영상에서 식탁·의자·식기를 찾는다. 시나리오에서는 4단계 "찾기"(손목 USB 카메라의 2D 박스를 높이를 아는 평면에 투영 → 3D 위치. 이 카메라는 깊이가 없다. 설계 개요 "기술 스택")와 8단계 "완료 확인"(자리별 식기 세트 수 세기)에 쓴다 ([설계 개요](../../../docs/design/overview.md)).

## 들어 있는 것

| 파일 | 설명 |
|---|---|
| `yolo_furniture.py` | `/camera/color/image_raw` 영상에서 의자·식탁(사전학습 YOLO11n의 COCO 클래스 56·60)을 찾아, 박스를 그린 영상을 `/perception/furniture/annotated`로 발행 |

아직 ROS 패키지 설정(`package.xml`, `setup.py`)은 없다. 그래서 `colcon build`로 빌드되지 않고, 파이썬 파일을 직접 실행한다.

## 실행 방법

[PR #18](https://github.com/innomvation/robot-programming-team-project/pull/18)에 적힌 확인 방법 그대로다 (Ubuntu 24.04 + Jazzy, Webots LIMO 시뮬을 켠 상태).

```bash
python3 table_setting_ws/src/ts_perception/yolo_furniture.py
ros2 run rqt_image_view rqt_image_view   # /perception/furniture/annotated 선택
```

- 필요한 것: `ultralytics`, `torch`, `cv_bridge`. 모델 파일 `yolo11n.pt`는 저장소에 넣지 않았다 (PR #18).
- 실물 LIMO(Humble)와 Jazzy 통합 환경에서는 아직 확인하지 않았다 (PR #18).

## 담당

김정후 (GitHub `alzz16`). 출처: [11/8 담당 재분배](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/status/2026-11-06-demo-scenario.md) 4-1절.

## 상태와 관련 PR

| 대상 | 상태 | PR |
|---|---|---|
| 의자·식탁 | `dev`에 합쳐짐, 시뮬 카메라에서 확인 | [#18](https://github.com/innomvation/robot-programming-team-project/pull/18) |
| 젓가락 | 열림. 오탐이 많다는 기록이 있음 (시나리오 표, 11/8) | [#37](https://github.com/innomvation/robot-programming-team-project/pull/37) |
| 흰 종이컵 | 열림. 모델과 노드 | [#43](https://github.com/innomvation/robot-programming-team-project/pull/43) |
| 일회용 접시 | 열림. 시험 사진 기준 mAP50 99.08%, 실물 성능 미검증 | [#46](https://github.com/innomvation/robot-programming-team-project/pull/46) |
| 찾기 서버 (YOLO + 평면 투영 → 3D, `/ts/find_object`) | 아직 없음. 인터페이스는 [#45](https://github.com/innomvation/robot-programming-team-project/pull/45)에서 정함 | — |
