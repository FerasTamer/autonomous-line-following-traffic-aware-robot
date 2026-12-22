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
from pathlib import Path
from typing import Any

from vision.debounce import DebounceState, update
from vision.protocol import command_for_label, keepalive_command
from vision.udp_communication import CommandLink

log = logging.getLogger(__name__)

BOX_COLOR = (180, 40, 230)  # BGR, magenta-pink: stands out against road scenes
TEXT_COLOR = (255, 255, 255)
PANEL_COLOR = (25, 25, 25)
FONT = 2  # cv2.FONT_HERSHEY_DUPLEX (module level stays free of the cv2 import)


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
    save_dir: str | None = None  # save the annotated frame that triggered each command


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


def _chip(img: Any, text: str, x: int, y: int, scale: float, color: tuple[int, int, int]) -> None:
    """Filled label chip with its top-left corner at (x, y), kept inside the image."""
    import cv2

    (tw, th), base = cv2.getTextSize(text, FONT, scale, 1)
    pad = max(4, int(6 * scale))
    h, w = img.shape[:2]
    x = min(max(0, x), max(0, w - tw - 2 * pad))
    y = min(max(0, y), max(0, h - th - base - 2 * pad))
    cv2.rectangle(img, (x, y), (x + tw + 2 * pad, y + th + base + 2 * pad), color, cv2.FILLED)
    cv2.putText(img, text, (x + pad, y + pad + th), FONT, scale, TEXT_COLOR, 1, cv2.LINE_AA)


def _draw(img: Any, detections: list[Detection], threshold: float, fps: float, command: str | None) -> None:
    import cv2

    scale = max(0.5, img.shape[1] / 1100)
    thickness = max(2, round(img.shape[1] / 320))
    for d in detections:
        if d.confidence < threshold:
            continue
        x1, y1, x2, y2 = d.box
        cv2.rectangle(img, (x1, y1), (x2, y2), BOX_COLOR, thickness, cv2.LINE_AA)
        label = f"{d.label}  {d.confidence:.2f}"
        (_, th), base = cv2.getTextSize(label, FONT, scale, 1)
        chip_h = th + base + 2 * max(4, int(6 * scale))
        _chip(img, label, x1 - thickness // 2, y1 - chip_h if y1 >= chip_h else y1, scale, BOX_COLOR)
    status = f"{fps:4.1f} FPS   command: {command or '-'}"
    _chip(img, status, 8, img.shape[0], scale, PANEL_COLOR)  # bottom-left: clear of label chips at the top


def _save(save_dir: str, index: int, label: str, img: Any) -> None:
    import cv2

    name = f"{index:02d}_{label.replace(' ', '_')}.jpg"
    path = Path(save_dir) / name
    if cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        log.info("saved %s", path)
    else:
        log.error("could not write %s", path)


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

    state, frames, fps, infer_ms, saved = DebounceState(), 0, 0.0, 0.0, 0
    if cfg.save_dir:
        Path(cfg.save_dir).mkdir(parents=True, exist_ok=True)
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
            if cfg.show or (cfg.save_dir and event):
                command = command_for_label(state.confirmed) if state.confirmed else None
                _draw(img, detections, cfg.confidence, fps, command)
            if cfg.save_dir and event:
                saved += 1
                _save(cfg.save_dir, saved, event, img)
            if cfg.show:
                cv2.imshow("Traffic-sign detection", img)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        log.info("stopped by Ctrl+C")
    finally:
        cap.release()
        if cfg.show:
            cv2.destroyAllWindows()
        if frames:
            log.info("%d frames, %.1f FPS (smoothed), %.1f ms mean inference", frames, fps, infer_ms / frames)
