"""Real-time traffic-sign detection loop (YOLOv8) feeding the robot command link.

Per frame: run the detector, keep the single most confident detection above the
threshold, confirm it over several frames (vision.debounce), and send a command
only when the confirmed sign changes. Heartbeats keep the robot's link watchdog
alive. Class names come from the trained weights, not from a hard-coded list.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

from vision.debounce import DebounceState, update
from vision.protocol import command_for_label, keepalive_command
from vision.udp_communication import CommandLink

log = logging.getLogger(__name__)

BOX_COLOR = (255, 0, 255)


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    box: tuple[int, int, int, int] = (0, 0, 0, 0)


@dataclass(frozen=True)
class LoopConfig:
    confidence: float = 0.8
    confirm_frames: int = 3
    release_frames: int = 5
    show: bool = True


def pick_best(detections: Iterable[Detection], threshold: float) -> Detection | None:
    passing = [d for d in detections if d.confidence >= threshold]
    return max(passing, key=lambda d: d.confidence, default=None)


def _to_detections(result: Any, names: dict[int, str]) -> list[Detection]:
    out = []
    for box in result.boxes:
        x1, y1, x2, y2 = (int(v) for v in box.xyxy[0])
        cls = int(box.cls[0])
        out.append(Detection(names.get(cls, f"class_{cls}"), float(box.conf[0]), (x1, y1, x2, y2)))
    return out


def _draw(img: Any, detections: list[Detection], threshold: float, fps: float) -> None:
    import cv2

    for d in detections:
        if d.confidence < threshold:
            continue
        x1, y1, x2, y2 = d.box
        cv2.rectangle(img, (x1, y1), (x2, y2), BOX_COLOR, 3)
        cv2.putText(
            img,
            f"{d.label} {d.confidence:.2f}",
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            BOX_COLOR,
            2,
        )
    cv2.putText(img, f"{fps:.1f} FPS", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)


def _handle_event(label: str, link: CommandLink | None) -> None:
    command = command_for_label(label)
    if command is None:
        log.warning("no robot command for class %r", label)
    elif link is None:
        log.info("[dry-run] would send %s", command)
    else:
        link.send_command(command)


def run(cap: Any, model: Any, link: CommandLink | None, cfg: LoopConfig) -> None:
    import cv2

    state, frames, fps, infer_ms = DebounceState(), 0, 0.0, 0.0
    prev = time.perf_counter()
    try:
        while True:
            ok, img = cap.read()
            if not ok:
                log.info("video source ended")
                break
            result = model(img, verbose=False)[0]
            detections = _to_detections(result, model.names)
            best = pick_best(detections, cfg.confidence)
            state, event = update(state, best.label if best else None, cfg.confirm_frames, cfg.release_frames)
            if event:
                _handle_event(event, link)
            if link:
                link.tick(keepalive_command(state.confirmed))

            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(now - prev, 1e-6) if frames else 1.0 / max(now - prev, 1e-6)
            prev, frames = now, frames + 1
            infer_ms += result.speed.get("inference", 0.0)
            if cfg.show:
                _draw(img, detections, cfg.confidence, fps)
                cv2.imshow("Traffic-sign detection", img)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        cap.release()
        if cfg.show:
            cv2.destroyAllWindows()
        if frames:
            log.info("%d frames, %.1f FPS (smoothed), %.1f ms mean inference", frames, fps, infer_ms / frames)
