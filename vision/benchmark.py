"""Measure YOLOv8 inference latency on this machine (model only, no camera, no UDP).

    python -m vision.benchmark --weights best.pt              # GPU if available, then CPU
    python -m vision.benchmark --weights best.pt --runs 500

Frames are 640x480 like a typical webcam image. Timing covers the full Ultralytics call
(pre-processing, network, NMS), which is what the live loop pays per frame. Latency barely
depends on image content, so a fixed frame is enough; the live FPS also includes camera capture
and drawing, so it is always somewhat lower.
"""

from __future__ import annotations

import argparse
import logging
import platform
import time
from dataclasses import dataclass

import numpy as np

log = logging.getLogger("benchmark")
FRAME_SHAPE = (480, 640, 3)  # height, width, channels of a typical webcam frame


@dataclass(frozen=True)
class LatencyStats:
    device: str
    runs: int
    mean_ms: float
    p50_ms: float
    p95_ms: float

    @property
    def fps(self) -> float:
        return 1000.0 / self.mean_ms


def summarize(device: str, latencies_s: list[float]) -> LatencyStats:
    if not latencies_s:
        raise ValueError("no timings to summarize")
    ms = np.asarray(latencies_s) * 1000.0
    return LatencyStats(
        device, len(ms), float(ms.mean()), float(np.percentile(ms, 50)), float(np.percentile(ms, 95))
    )


def time_model(model, device: str, runs: int, warmup: int, seed: int = 0) -> LatencyStats:
    import torch

    frame = np.random.default_rng(seed).integers(0, 256, FRAME_SHAPE, dtype=np.uint8)
    for _ in range(warmup):
        model(frame, device=device, verbose=False)
    latencies = []
    for _ in range(runs):
        if device != "cpu":
            torch.cuda.synchronize()
        start = time.perf_counter()
        model(frame, device=device, verbose=False)
        if device != "cpu":
            torch.cuda.synchronize()
        latencies.append(time.perf_counter() - start)
    return summarize(device, latencies)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--weights", required=True, help="trained YOLOv8 weights (best.pt)")
    p.add_argument("--runs", type=int, default=300)
    p.add_argument("--warmup", type=int, default=30)
    p.add_argument("--cpu-runs", type=int, default=50, help="CPU is slow; fewer runs (0 to skip)")
    args = p.parse_args()
    if args.runs <= 0 or args.warmup < 0 or args.cpu_runs < 0:
        p.error("--runs must be positive; --warmup and --cpu-runs non-negative")
    return args


def main() -> None:
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    import torch
    from ultralytics import YOLO

    model = YOLO(args.weights)
    log.info(
        "weights %s, imgsz %s, torch %s, %s",
        args.weights,
        model.overrides.get("imgsz"),
        torch.__version__,
        platform.processor() or platform.machine(),
    )
    plans = []
    if torch.cuda.is_available():
        plans.append(("cuda:0", args.runs, torch.cuda.get_device_name(0)))
    if args.cpu_runs:
        plans.append(("cpu", args.cpu_runs, "CPU"))
    for device, runs, name in plans:
        stats = time_model(model, device, runs, args.warmup if device != "cpu" else min(args.warmup, 5))
        log.info(
            "%-32s %4d runs: mean %.1f ms, p50 %.1f ms, p95 %.1f ms -> %.0f FPS",
            name,
            stats.runs,
            stats.mean_ms,
            stats.p50_ms,
            stats.p95_ms,
            stats.fps,
        )


if __name__ == "__main__":
    main()
