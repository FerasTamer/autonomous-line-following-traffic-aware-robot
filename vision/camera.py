"""Video source: a local camera index (e.g. a phone exposed as a webcam) or a stream URL."""

from __future__ import annotations

from typing import Any

FRAME_WIDTH = 1280
FRAME_HEIGHT = 720


def parse_source(source: str) -> int | str:
    """'1' -> camera index 1; anything else (URL / file path) is passed through."""
    return int(source) if source.isdigit() else source


def open_camera(source: int | str) -> Any:
    import cv2  # imported lazily so the decision layer is testable without OpenCV

    cap = cv2.VideoCapture(source)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open video source {source!r}")
    return cap
