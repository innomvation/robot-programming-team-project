#!/usr/bin/env python3
"""Mark one selected object throughout a Physical AI Manager LeRobot episode.

``annotate`` needs OpenCV and Ultralytics. ``export`` needs OpenCV, PyArrow and
LeRobot. They may be run from different Python environments. The input dataset
is never modified. Ambiguous or lost targets are left unmarked and reported.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path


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
    """Shared rendering contract for offline conversion and future live ACT input."""
    import cv2

    marked = image.copy()
    if detection is None:
        return marked
    x1, y1, x2, y2 = detection.box
    cv2.rectangle(marked, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    cv2.drawMarker(marked, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
    return marked


def dataset_paths(dataset: Path, episode: int) -> tuple[dict, Path, Path, int]:
    info = json.loads((dataset / "meta" / "info.json").read_text(encoding="utf-8"))
    image_keys = [key for key, feature in info["features"].items() if feature["dtype"] == "video"]
    if len(image_keys) != 1:
        raise ValueError(f"Expected one camera in this prototype; found {image_keys}")
    video_key = image_keys[0]
    chunk = episode // int(info["chunks_size"])
    pattern = dict(episode_chunk=chunk, episode_index=episode, video_key=video_key)
    video = dataset / info["video_path"].format(**pattern)
    parquet = dataset / info["data_path"].format(**pattern)
    if not video.is_file() or not parquet.is_file():
        raise FileNotFoundError(f"Missing episode {episode}: {video} or {parquet}")
    return info, video, parquet, chunk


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


def choose_interactively(frame, candidates: list[Detection], frame_index: int) -> tuple[int, int]:
    import cv2

    chosen: list[tuple[int, int]] = []
    preview = frame.copy()
    for candidate in candidates:
        x1, y1, x2, y2 = candidate.box
        cv2.rectangle(preview, (x1, y1), (x2, y2), (255, 180, 0), 1)

    def on_click(event, x, y, _flags, _data):
        if event == cv2.EVENT_LBUTTONDOWN and containing_detection(candidates, x, y):
            chosen[:] = [(x, y)]

    window = f"Episode target - frame {frame_index} (click target, Enter to confirm)"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, on_click)
    try:
        while True:
            shown = preview.copy()
            if chosen:
                selected = containing_detection(candidates, *chosen[0])
                shown = draw_target(shown, selected)
            cv2.imshow(window, shown)
            key = cv2.waitKey(30) & 0xFF
            if key in (13, 10) and chosen:
                return chosen[0]
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                raise RuntimeError("Target selection cancelled")
    finally:
        cv2.destroyWindow(window)


def load_corrections(path: Path | None) -> dict[int, tuple[int, int]]:
    if path is None:
        return {}
    entries = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(entries, list):
        raise ValueError("Corrections must be a JSON array of {frame, point:[x,y]}")
    output = {}
    for entry in entries:
        frame, point = int(entry["frame"]), entry["point"]
        if frame in output or len(point) != 2:
            raise ValueError("Duplicate frame or invalid correction point")
        output[frame] = (int(point[0]), int(point[1]))
    return output


def annotate(args) -> None:
    import cv2
    from ultralytics import YOLO

    dataset, output = args.dataset.resolve(), args.output.resolve()
    if output.exists():
        raise FileExistsError(f"Output already exists; choose a new directory: {output}")
    info, video_path, parquet_path, _ = dataset_paths(dataset, args.episode)
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {video_path}")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = float(cap.get(cv2.CAP_PROP_FPS)) or float(info["fps"])
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    start = args.start_frame
    stop = total if args.stop_frame is None else min(total, args.stop_frame)
    if not 0 <= start <= args.seed_frame < stop:
        raise ValueError("Require 0 <= start-frame <= seed-frame < stop-frame <= video length")
    if args.target_end_frame is not None and not args.seed_frame < args.target_end_frame <= stop:
        raise ValueError("Require seed-frame < target-end-frame <= stop-frame")
    if args.handoff_width_ratio is not None:
        if not 0 < args.handoff_width_ratio <= 1:
            raise ValueError("Require 0 < handoff-width-ratio <= 1")
        if args.target_end_frame is not None:
            raise ValueError("Choose either target-end-frame or handoff-width-ratio")
    if args.handoff_consecutive < 1:
        raise ValueError("Require handoff-consecutive >= 1")
    corrections = load_corrections(args.corrections)
    if any(frame < start or frame >= stop for frame in corrections):
        raise ValueError("Correction frame outside selected range")
    model = YOLO(str(args.model.resolve()))
    expected_names = {
        "plate": {"plate", "white_disposable_plate"},
        "cup": {"cup", "paper_cup", "plain_white_paper_cup"},
        "chopsticks": {"chopsticks", "wooden_chopsticks", "wrapped_wooden_chopsticks"},
        "spoon": {"spoon", "disposable_plastic_spoon"},
    }
    model_names = set(model.names.values())
    if len(model_names) != 1 or not model_names.issubset(expected_names[args.object]):
        raise ValueError(f"Model class {model_names} does not match --object {args.object}")
    output.mkdir(parents=True)
    writer = cv2.VideoWriter(
        str(output / "target_marked.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)
    )
    if not writer.isOpened():
        cap.release()
        raise RuntimeError("Could not create MP4 writer")
    previous: Detection | None = None
    selected_point: tuple[int, int] | None = None
    cue_end_frame = args.target_end_frame
    cue_end_reason = "confirmed_grasp" if cue_end_frame is not None else None
    close_streak = 0
    records: list[dict] = []
    review_frames: list[int] = []
    samples = []
    try:
        for frame_index in range(stop):
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError(f"Video ended early at frame {frame_index}")
            if frame_index < start:
                continue
            target = None
            status = "before_selection"
            if cue_end_frame is not None and frame_index >= cue_end_frame:
                status = "after_target_handoff"
            elif frame_index >= args.seed_frame:
                candidates = model_detections(model, frame, args.confidence, args.image_size, args.device)
                point = corrections.get(frame_index)
                if frame_index == args.seed_frame:
                    point = tuple(args.point) if args.point else point
                    if point is None:
                        point = choose_interactively(frame, candidates, frame_index)
                    selected_point = point
                if point is not None:
                    target = containing_detection(candidates, *point)
                    if target is None:
                        raise ValueError(f"No YOLO box contains click {point} at frame {frame_index}")
                    previous = target
                    status = "selected" if frame_index == args.seed_frame else "corrected"
                elif previous is not None:
                    target, status = associate(previous, candidates)
                    if target is not None:
                        previous = target
                    else:
                        previous = None  # Do not silently reacquire another identical object.
                else:
                    status = "lost"
                if target is not None and args.handoff_width_ratio is not None:
                    width_ratio = (target.box[2] - target.box[0]) / width
                    close_streak = close_streak + 1 if width_ratio >= args.handoff_width_ratio else 0
                    if close_streak >= args.handoff_consecutive:
                        cue_end_frame = frame_index + 1
                        cue_end_reason = "box_width_ratio"
                elif target is None:
                    close_streak = 0
            if status in ("lost", "ambiguous"):
                review_frames.append(frame_index)
            marked = draw_target(frame, target)
            writer.write(marked)
            record = {
                "frame_index": frame_index,
                "video_frame_index": frame_index - start,
                "timestamp_s": round(frame_index / fps, 6),
                "status": status,
                "target_visible": None if status == "after_target_handoff" else target is not None,
                "target_marked": target is not None,
                "box_xyxy": list(target.box) if target else None,
                "confidence": round(target.confidence, 6) if target else None,
            }
            records.append(record)
            if frame_index in (start, args.seed_frame, min(stop - 1, args.seed_frame + 30), stop - 1):
                samples.append((frame_index, status, marked.copy()))
            if args.progress_every and len(records) % args.progress_every == 0:
                print(f"{len(records)}/{stop - start} frames", flush=True)
    finally:
        cap.release()
        writer.release()
    if not records:
        raise ValueError("No video frames processed")
    # A training-ready episode must have a goal at policy start and an
    # unambiguous cue until handoff; later frames use the unmarked camera image.
    acceptable = {"selected", "tracked", "corrected", "after_target_handoff"}
    ready = start == 0 and args.seed_frame == 0 and stop == total and all(r["status"] in acceptable for r in records)
    manifest = {
        "schema_version": 1,
        "source_dataset": str(dataset),
        "source_video": str(video_path),
        "source_parquet": str(parquet_path),
        "episode_index": args.episode,
        "object": args.object,
        "outcome": args.outcome,
        "model": str(args.model.resolve()),
        "model_class": next(iter(model_names)),
        "start_frame": start,
        "stop_frame": stop,
        "source_video_frames": total,
        "fps": fps,
        "selected_frame": args.seed_frame,
        "target_end_frame": args.target_end_frame,
        "cue_end_frame": cue_end_frame,
        "cue_end_reason": cue_end_reason,
        "handoff_width_ratio": args.handoff_width_ratio,
        "handoff_consecutive": args.handoff_consecutive if args.handoff_width_ratio is not None else None,
        "selected_point_xy": list(selected_point) if selected_point else None,
        "training_ready": ready,
        "marked_video": "target_marked.mp4",
        "annotations": "frames.jsonl",
    }
    (output / "selection.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    with (output / "frames.jsonl").open("w", encoding="utf-8") as fh:
        for record in records:
            fh.write(json.dumps(record, ensure_ascii=False) + "\n")
    summary = {
        "total_processed": len(records),
        "marked": sum(r["target_marked"] for r in records),
        "before_selection": sum(r["status"] == "before_selection" for r in records),
        "uncertain_frames": review_frames,
        "cue_end_frame": cue_end_frame,
        "cue_end_reason": cue_end_reason,
        "training_ready": ready,
        "reason_if_not_ready": None if ready else "Late selection, incomplete clip, or missing/uncertain target frames",
        "human_review_required": True,
    }
    (output / "review.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    if samples:
        import numpy as np

        tiles = []
        for frame_index, status, image in samples:
            tile = cv2.resize(image, (width // 2, height // 2))
            cv2.putText(tile, f"frame {frame_index}: {status}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
            tiles.append(tile)
        blank = np.zeros_like(tiles[0])
        while len(tiles) < 4:
            tiles.append(blank)
        cv2.imwrite(str(output / "review_sheet.jpg"), np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:4]))))
    print(json.dumps({"output": str(output), **summary}, ensure_ascii=False), flush=True)


def export(args) -> None:
    """Write selected, reviewed episodes as a new LeRobot dataset; never alter source."""
    import cv2
    import numpy as np
    import pyarrow.parquet as pq
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(f"Output already exists: {output}")
    selections = []
    for directory in args.annotations:
        directory = directory.resolve()
        manifest = json.loads((directory / "selection.json").read_text(encoding="utf-8"))
        review = json.loads((directory / "review.json").read_text(encoding="utf-8"))
        if not manifest["training_ready"] and not args.allow_test_only:
            raise ValueError(f"Not training-ready: {directory}; use --allow-test-only only for pipeline checks")
        if review["uncertain_frames"] and not args.allow_test_only:
            raise ValueError(f"Uncertain frames: {directory}")
        if not args.reviewed and not args.allow_test_only:
            raise ValueError("Human review of the marked video is required; pass --reviewed after inspecting it")
        if manifest.get("outcome") != "success" and not args.allow_test_only:
            raise ValueError(f"Only confirmed successful demonstrations can be exported for training: {directory}")
        selections.append((directory, manifest))
    if not selections:
        raise ValueError("Provide at least one annotation directory")
    first_source = args.source_dataset.resolve() if args.source_dataset else Path(selections[0][1]["source_dataset"])
    first_info = json.loads((first_source / "meta" / "info.json").read_text(encoding="utf-8"))
    image_keys = [key for key, feature in first_info["features"].items() if feature["dtype"] == "video"]
    image_key = image_keys[0]
    features = {key: first_info["features"][key] for key in (image_key, "observation.state", "action")}
    dataset = LeRobotDataset.create(
        args.repo_id, int(first_info["fps"]), features, root=output,
        robot_type=first_info.get("robot_type", "omx_f"), use_videos=True,
    )
    try:
        for directory, manifest in selections:
            source = args.source_dataset.resolve() if args.source_dataset else Path(manifest["source_dataset"])
            info, _video, parquet_path, _chunk = dataset_paths(source, int(manifest["episode_index"]))
            if int(info["fps"]) != int(first_info["fps"]):
                raise ValueError("All source datasets must use the same FPS")
            if image_key not in info["features"]:
                raise ValueError(f"Camera feature {image_key} not present in {source}")
            table = pq.read_table(parquet_path, columns=["observation.state", "action"])
            if int(manifest["source_video_frames"]) != table.num_rows:
                raise ValueError(f"Source video/parquet frame count differs: {directory}")
            stop = int(manifest["stop_frame"])
            start = int(manifest["start_frame"])
            if stop > table.num_rows:
                raise ValueError(f"Video extends beyond parquet rows: {directory}")
            cap = cv2.VideoCapture(str(directory / manifest["marked_video"]))
            if not cap.isOpened():
                raise RuntimeError(f"Cannot open marked video: {directory}")
            states = table["observation.state"].to_pylist()
            actions = table["action"].to_pylist()
            count = 0
            try:
                for frame_index in range(start, stop):
                    ok, image = cap.read()
                    if not ok:
                        raise RuntimeError(f"Marked video ended at frame {frame_index}")
                    dataset.add_frame({
                        image_key: cv2.cvtColor(image, cv2.COLOR_BGR2RGB),
                        "observation.state": np.asarray(states[frame_index], dtype=np.float32),
                        "action": np.asarray(actions[frame_index], dtype=np.float32),
                        "task": f"pick selected {manifest['object']}",
                    })
                    count += 1
                if cap.read()[0]:
                    raise ValueError(f"Marked video has extra frames: {directory}")
            finally:
                cap.release()
            dataset.save_episode()
            print(f"exported episode {manifest['episode_index']}: {count} frames", flush=True)
        dataset.finalize()
    except Exception:
        # Keep the partial output for inspection rather than silently deleting it.
        raise
    if args.allow_test_only:
        (output / "TEST_ONLY.txt").write_text(
            "Pipeline check only. Target cues, episode outcomes, or human review may be incomplete. "
            "Do not use for final ACT training.\n",
            encoding="utf-8",
        )
    print(f"LeRobot dataset: {output}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    a = commands.add_parser("annotate", help="Choose and track a target in one recorded episode")
    a.add_argument("--dataset", type=Path, required=True, help="Physical AI Manager LeRobot dataset root")
    a.add_argument("--episode", type=int, required=True)
    a.add_argument("--object", required=True, choices=["plate", "cup", "chopsticks", "spoon"])
    a.add_argument("--outcome", choices=["unknown", "success", "failure"], default="unknown",
                   help="Human-observed grasp outcome; only success can be exported for training")
    a.add_argument("--model", type=Path, required=True, help="Single-class YOLO best.pt for --object")
    a.add_argument("--output", type=Path, required=True, help="New output directory; existing data is never replaced")
    a.add_argument("--start-frame", type=int, default=0)
    a.add_argument("--stop-frame", type=int)
    a.add_argument("--seed-frame", type=int, default=0, help="Frame where the target is first visible")
    a.add_argument("--target-end-frame", type=int, help="First frame after confirmed grasp; marker is omitted after this frame")
    a.add_argument("--handoff-width-ratio", type=float,
                   help="Stop marking after the selected box spans this fraction of image width for consecutive frames")
    a.add_argument("--handoff-consecutive", type=int, default=3,
                   help="Consecutive wide target boxes required for automatic handoff (default: 3)")
    a.add_argument("--point", type=int, nargs=2, metavar=("X", "Y"), help="Headless alternative to clicking")
    a.add_argument("--corrections", type=Path, help="JSON list of {frame, point:[x,y]} to reselect after loss")
    a.add_argument("--confidence", type=float, default=0.20)
    a.add_argument("--image-size", type=int, default=960)
    a.add_argument("--device", help="Ultralytics device, e.g. 0 or cpu (default: auto)")
    a.add_argument("--progress-every", type=int, default=100)
    a.set_defaults(func=annotate)
    e = commands.add_parser("export", help="Create a new LeRobot dataset from reviewed marked episodes")
    e.add_argument("--annotations", type=Path, nargs="+", required=True, help="One or more annotate output directories")
    e.add_argument("--output", type=Path, required=True)
    e.add_argument("--repo-id", default="local/omx_goal_marked")
    e.add_argument("--source-dataset", type=Path, help="Override source path after copying the original dataset")
    e.add_argument("--reviewed", action="store_true", help="Confirm a person inspected the complete marked video")
    e.add_argument("--allow-test-only", action="store_true", help="Export invalid clips for pipeline testing; marks output TEST_ONLY")
    e.set_defaults(func=export)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
