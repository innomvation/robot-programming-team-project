"""목표 물체 표시 규칙. 학습 데이터 정제(curate_target_episode.py)와 실시간 실행(act_target_server.py)이 같이 쓴다.

모델은 "목표 물체에만 초록 박스+십자가 그려진 영상"으로 학습했다. 실행할 때도 같은 규칙으로 표시해야 하므로
표시·추적·종료 규칙은 이 파일 한 곳에만 둔다. 이 모듈은 ROS 2에 의존하지 않는다.

규칙(학습 데이터 생성 때와 같다):
- 시작 화면에서 YOLO 박스 중 중심 x가 가장 왼쪽인 것을 목표로 고른다.
- 이후 프레임에서는 이전 박스와 겹침·크기·거리로 같은 개체를 잇는다. 놓치거나 모호하면 다른 물체로 바꾸지 않는다.
- 목표 박스 폭이 화면 폭의 handoff_width_ratio 이상인 프레임이 handoff_consecutive번 이어지면
  다음 프레임부터 표시를 끄고 다시 켜지 않는다. 이는 영상상 접근 지표이며 실제 거리나 쥠 판정이 아니다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Detection:
    box: tuple[int, int, int, int]
    confidence: float


def intersection_over_union(a: tuple[int, ...], b: tuple[int, ...]) -> float:
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    overlap = max(0, x2 - x1) * max(0, y2 - y1)
    area_a = max(0, a[2] - a[0]) * max(0, a[3] - a[1])
    area_b = max(0, b[2] - b[0]) * max(0, b[3] - b[1])
    return overlap / max(1, area_a + area_b - overlap)


def containing_detection(detections: list[Detection], x: int, y: int) -> Detection | None:
    inside = [d for d in detections if d.box[0] <= x <= d.box[2] and d.box[1] <= y <= d.box[3]]
    # Smallest box is most specific when overlapping proposals both contain the click.
    return min(inside, key=lambda d: (d.box[2] - d.box[0]) * (d.box[3] - d.box[1]), default=None)


def associate(previous: Detection, candidates: list[Detection]) -> tuple[Detection | None, str]:
    """Match a previously selected box conservatively; never silently switch identity."""
    px = (previous.box[0] + previous.box[2]) / 2
    py = (previous.box[1] + previous.box[3]) / 2
    pw = max(1, previous.box[2] - previous.box[0])
    ph = max(1, previous.box[3] - previous.box[1])
    ranked: list[tuple[float, Detection]] = []
    for candidate in candidates:
        box = candidate.box
        cw, ch = max(1, box[2] - box[0]), max(1, box[3] - box[1])
        size_ratio = (cw * ch) / (pw * ph)
        if not 0.35 <= size_ratio <= 2.8:
            continue
        overlap = intersection_over_union(previous.box, box)
        cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        distance = math.hypot((cx - px) / pw, (cy - py) / ph)
        if overlap < 0.12 or distance > 0.8:
            continue
        ranked.append((overlap - 0.15 * distance, candidate))
    if not ranked:
        return None, "lost"
    ranked.sort(key=lambda item: item[0], reverse=True)
    if len(ranked) > 1 and ranked[0][0] - ranked[1][0] < 0.12:
        return None, "ambiguous"
    return ranked[0][1], "tracked"


def draw_target(image, detection: Detection | None):
    """Shared rendering contract for offline conversion and live ACT input."""
    import cv2

    marked = image.copy()
    if detection is None:
        return marked
    x1, y1, x2, y2 = detection.box
    cv2.rectangle(marked, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    cv2.drawMarker(marked, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
    return marked


def model_detections(model, frame, confidence: float, image_size: int, device: str | None) -> list[Detection]:
    kwargs = dict(conf=confidence, imgsz=image_size, verbose=False)
    if device:
        kwargs["device"] = device
    result = model.predict(frame, **kwargs)[0]
    if result.boxes is None:
        return []
    return [
        Detection(tuple(round(v) for v in box.xyxy[0].tolist()), float(box.conf[0]))
        for box in result.boxes
    ]


# 실행을 계속해도 되는 상태. 그 밖의 상태(lost, ambiguous, no_target)에서는 멈춘다.
OK_STATUSES = {"selected", "tracked", "held", "after_target_handoff"}


class TargetTracker:
    """실시간 프레임 열에서 목표 하나를 고르고 추적하며 표시한다. BGR 프레임(OpenCV 기본)을 넣는다.

    start(frame): 시작 화면에서 가장 왼쪽 박스를 목표로 고른다(학습 데이터 생성과 같은 규칙).
    update(frame): 이후 프레임마다 호출한다. (표시된 프레임, 정보 dict)를 돌려준다.

    정보 dict의 status:
      selected / tracked            표시 중
      held                          탐지가 잠깐 끊겨 직전 박스를 유지하는 중(max_missed_frames까지)
      after_target_handoff          접근 종료 조건을 만족해 표시를 껐다(정상)
      lost / ambiguous              목표를 놓쳤거나 후보가 모호함 -> 실행을 멈춰야 한다
      no_target                     시작 화면에서 후보가 없음
      idle                          아직 start()를 호출하지 않음
    """

    def __init__(self, model, confidence: float = 0.20, image_size: int = 960, device: str | None = None,
                 handoff_width_ratio: float | None = 0.40, handoff_consecutive: int = 3,
                 max_missed_frames: int = 5):
        names = set(model.names.values())
        if len(names) != 1:
            raise ValueError(f"단일 클래스 모델이어야 한다: {names}")
        self.model = model
        self.confidence = confidence
        self.image_size = image_size
        self.device = device
        self.handoff_width_ratio = handoff_width_ratio
        self.handoff_consecutive = handoff_consecutive
        # 0이면 학습 데이터 생성 때와 완전히 같다(탐지가 한 프레임만 끊겨도 lost). 실제 카메라는 JPEG 압축 때문에
        # 신뢰도가 한 프레임 임계값 아래로 떨어지는 일이 있어 기본 5프레임(30fps에서 약 0.17초)까지 직전 박스를 유지한다.
        self.max_missed_frames = max_missed_frames
        self.reset()

    def reset(self) -> None:
        self.previous: Detection | None = None
        self.started = False
        self.cue_ended = False
        self.close_streak = 0
        self.missed = 0
        self.frame_index = -1
        self.status = "idle"

    def _info(self, target: Detection | None, width: int) -> dict:
        return {
            "frame_index": self.frame_index,
            "status": self.status,
            "target_marked": target is not None,
            "box_xyxy": list(target.box) if target else None,
            "confidence": round(target.confidence, 6) if target else None,
            "width_ratio": round((target.box[2] - target.box[0]) / width, 4) if target else None,
            "cue_ended": self.cue_ended,
            "ok": self.status in OK_STATUSES,
        }

    def _count_handoff(self, target: Detection | None, width: int) -> None:
        if target is not None and self.handoff_width_ratio is not None:
            ratio = (target.box[2] - target.box[0]) / width
            self.close_streak = self.close_streak + 1 if ratio >= self.handoff_width_ratio else 0
            if self.close_streak >= self.handoff_consecutive:
                self.cue_ended = True   # 이 프레임까지는 표시하고, 다음 프레임부터 끈다
        elif target is None:
            self.close_streak = 0

    def start(self, frame):
        """시작 화면에서 목표를 고른다. 후보가 없으면 status=no_target이고 started=False로 남는다."""
        self.reset()
        self.frame_index = 0
        width = frame.shape[1]
        candidates = model_detections(self.model, frame, self.confidence, self.image_size, self.device)
        if not candidates:
            self.status = "no_target"
            return frame.copy(), self._info(None, width)
        leftmost = min(candidates, key=lambda d: (d.box[0] + d.box[2]) / 2)
        point = (round((leftmost.box[0] + leftmost.box[2]) / 2), round((leftmost.box[1] + leftmost.box[3]) / 2))
        target = containing_detection(candidates, *point)
        self.started = True
        self.previous = target
        self.status = "selected"
        self._count_handoff(target, width)
        return draw_target(frame, target), self._info(target, width)

    def update(self, frame):
        if not self.started:
            return frame.copy(), {**self._info(None, frame.shape[1]), "status": self.status}
        self.frame_index += 1
        width = frame.shape[1]
        if self.cue_ended:
            self.status = "after_target_handoff"
            return frame.copy(), self._info(None, width)
        candidates = model_detections(self.model, frame, self.confidence, self.image_size, self.device)
        if self.previous is None:
            target, self.status = None, "lost"   # 놓친 뒤 같은 종류의 다른 물체를 새로 잡지 않는다
        else:
            target, self.status = associate(self.previous, candidates)
            if target is None and self.status == "lost" and self.missed < self.max_missed_frames:
                # 짧은 탐지 공백: 직전 박스를 그대로 표시하고 종료 조건 카운트는 건드리지 않는다.
                self.missed += 1
                self.status = "held"
                return draw_target(frame, self.previous), self._info(self.previous, width)
            self.missed = 0
            self.previous = target
        self._count_handoff(target, width)
        return draw_target(frame, target), self._info(target, width)
