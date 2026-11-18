"""11/18 (5) 시연장 바닥의 작은 트랙 (리드: 강의실 바닥에 실습실 트랙 같은 흰 바탕·검은 선이 일부 있음). 시뮬 월드(SCEN_TRACK=1)와
가구 기준 위치 노드의 바닥 선 보조가 같은 값을 쓴다. 크기·자리는 가정 (실물 확인 필요): 식기함과 식탁 1 사이 이동 길 위, 1.4 x 0.8 m.
선은 지도 축(0도/90도)과 나란하다. 실물에서는 트랙을 놓은 뒤 선 자리를 재서 이 파일을 고친다."""
CENTER = (-0.2, -0.7)
SIZE = (1.4, 0.8)
LINE_W = 0.03
INSET = 0.06


def lines():
    """검은 선 가운데 선분 [(x0, y0, x1, y1)] (지도 좌표): 바깥 사각형 4변 + 가운데 긴 선."""
    cx, cy = CENTER
    hx, hy = SIZE[0] / 2 - INSET, SIZE[1] / 2 - INSET
    return [(cx - hx, cy - hy, cx + hx, cy - hy), (cx - hx, cy + hy, cx + hx, cy + hy),
            (cx - hx, cy - hy, cx - hx, cy + hy), (cx + hx, cy - hy, cx + hx, cy + hy),
            (cx - hx, cy, cx + hx, cy)]
