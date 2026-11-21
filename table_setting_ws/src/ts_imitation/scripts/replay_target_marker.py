#!/usr/bin/env python3
"""녹화 영상을 실시간 표시기(TargetTracker)에 프레임 순서대로 넣고, 학습 데이터 생성 때 저장한 기록과 비교한다.

로봇·카메라·ROS 없이 실시간 표시기가 학습 때와 같은 표시를 만드는지 확인하는 용도다.
curate_target_episode.py annotate 가 만든 폴더(selection.json, frames.jsonl)가 비교 기준이다.

  python replay_target_marker.py --annotation <annotate 출력 폴더> --model <plate best.pt> [--jpeg-quality 90]

--jpeg-quality 를 주면 프레임을 JPEG로 한 번 압축했다 풀어서 넣는다(실행 때 카메라가 JPEG로 보내는 상황을 흉내).
"""
import argparse
import json
from pathlib import Path

import cv2
from ultralytics import YOLO

from target_marking import TargetTracker, intersection_over_union


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--annotation', type=Path, required=True)
    ap.add_argument('--model', type=Path, required=True)
    ap.add_argument('--device', default=None)
    ap.add_argument('--jpeg-quality', type=int, default=0, help='0이면 압축하지 않는다')
    ap.add_argument('--max-missed', type=int, default=5, help='0이면 학습 데이터 생성 때와 완전히 같은 규칙')
    ap.add_argument('--save-video', type=Path, help='표시된 영상을 저장한다')
    a = ap.parse_args()

    sel = json.loads((a.annotation / 'selection.json').read_text(encoding='utf-8'))
    ref = [json.loads(l) for l in (a.annotation / 'frames.jsonl').read_text(encoding='utf-8').splitlines()]
    cap = cv2.VideoCapture(sel['source_video'])
    if not cap.isOpened():
        raise SystemExit('원본 영상을 열 수 없다: ' + sel['source_video'])
    tracker = TargetTracker(YOLO(str(a.model)), device=a.device,
                            handoff_width_ratio=sel['handoff_width_ratio'],
                            handoff_consecutive=sel['handoff_consecutive'] or 3,
                            max_missed_frames=a.max_missed)
    writer = None
    status_diff, ious, live_end = [], [], None
    for i, r in enumerate(ref):
        ok, frame = cap.read()
        if not ok:
            raise SystemExit('영상이 %d프레임에서 끝남' % i)
        if a.jpeg_quality:
            frame = cv2.imdecode(cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, a.jpeg_quality])[1], 1)
        marked, info = tracker.start(frame) if i == 0 else tracker.update(frame)
        if a.save_video:
            if writer is None:
                a.save_video.parent.mkdir(parents=True, exist_ok=True)
                writer = cv2.VideoWriter(str(a.save_video), cv2.VideoWriter_fourcc(*'mp4v'), 30, (frame.shape[1], frame.shape[0]))
            writer.write(marked)
        if info['status'] == 'after_target_handoff' and live_end is None:
            live_end = i
        if info['status'] != r['status']:
            status_diff.append((i, r['status'], info['status']))
        if info['box_xyxy'] and r['box_xyxy']:
            ious.append(intersection_over_union(tuple(info['box_xyxy']), tuple(r['box_xyxy'])))
    if writer:
        writer.release()
    cap.release()

    ref_end = sel['cue_end_frame']
    out = {
        'annotation': a.annotation.name,
        'frames': len(ref),
        'jpeg_quality': a.jpeg_quality or None,
        'status_mismatch_frames': len(status_diff),
        'first_mismatches': status_diff[:5],
        'box_iou_mean': round(sum(ious) / len(ious), 4) if ious else None,
        'box_iou_min': round(min(ious), 4) if ious else None,
        'cue_end_frame_offline': ref_end,
        'cue_end_frame_live': live_end,
        'cue_end_match': ref_end == live_end,
    }
    print(json.dumps(out, ensure_ascii=False))


if __name__ == '__main__':
    main()
