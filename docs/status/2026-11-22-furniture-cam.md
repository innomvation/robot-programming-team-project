# 2026-11-22 몸통 카메라로 식기함·식탁 알아보기 (furniture_cam)

**결론:** 마커 없이 몸통 카메라(RGB + 깊이)로 식기함·식탁·헷갈리는 물건을 알아보는 노드를 만들고 시뮬에서 확인했다. 실물 확인은 아직 없다.
자세한 설명·출력 형식·숫자·한계: `table_setting_ws/src/ts_demo/perception/furniture_cam/README.md`.

- 깊이 기하(`scripts/furniture_depth.py`): 카메라(약 0.175 m)가 윗면(0.162~0.167 m)과 거의 같은 높이라 윗면 대신 옆면 띠로 변 길이를 잼. 시뮬에서 잰 변 중앙 오차 0.3 cm, 결정하면 96 % 맞음 (결정은 적음).
- YOLO(holder/table/distractor): Webots 자동 촬영 6,794 장으로 학습, 학습에 없는 시뮬 장면 mAP50 0.911. 실물 사진은 아직 학습에 없음.
- 노드(`scripts/furniture_cam.py`) → `/ts/furniture/camera_detections` (JSON). 러너 연결은 다른 세션이 할 일 (README "러너에 붙일 때").
- 막힌 것 / 다음: ① 실물 몸통 사진 300 장 라벨링 후 재학습 (README "실물 사진 추가 안내") ② YOLO 가 크기가 다른 검은 판도 holder 라고 하는 경향 → 러너는 깊이가 지지할 때만 등록 ③ 실물 깊이로 잡음·끝 손실 다시 재기.
- 데이터·모델(git 밖): `~/ts_furniture_data/` (capture/s1~s6, dataset, runs, models/furniture_v1_y8.pt·.onnx, simtest).
