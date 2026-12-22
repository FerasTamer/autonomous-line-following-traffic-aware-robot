"""The detection loop with a fake camera and a fake model (no weights, no window)."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from vision.detector import LoopConfig, run

NAMES = {0: "Stop", 1: "Speed Limit 80"}


class FakeCamera:
    def __init__(self, frames: int, interrupt_after: int | None = None):
        self.left, self.reads, self.interrupt_after, self.released = frames, 0, interrupt_after, False

    def read(self):
        if self.interrupt_after is not None and self.reads >= self.interrupt_after:
            raise KeyboardInterrupt
        self.reads += 1
        if self.left == 0:
            return False, None
        self.left -= 1
        return True, np.full((240, 320, 3), 200, np.uint8)

    def release(self):
        self.released = True


class FakeModel:
    """Sees label_ids[i] in frame i (None = nothing)."""

    names = NAMES

    def __init__(self, label_ids):
        self.label_ids, self.calls = list(label_ids), 0

    def __call__(self, img, verbose=False):
        cls = self.label_ids[self.calls]
        self.calls += 1
        boxes = [] if cls is None else [SimpleNamespace(xyxy=[(40, 30, 200, 190)], cls=[cls], conf=[0.93])]
        return [SimpleNamespace(boxes=boxes, speed={"inference": 5.0})]


def test_saves_one_annotated_frame_per_confirmed_command(tmp_path):
    seen = [0] * 4 + [None] * 6 + [1] * 4
    cfg = LoopConfig(confidence=0.5, confirm_frames=3, release_frames=5, show=False, save_dir=str(tmp_path))

    run(FakeCamera(len(seen)), FakeModel(seen), None, cfg)

    saved = sorted(p.name for p in tmp_path.iterdir())
    assert saved == ["01_Stop.jpg", "02_Speed_Limit_80.jpg"]
    assert all((tmp_path / name).stat().st_size > 0 for name in saved)


def test_nothing_saved_without_save_dir(tmp_path):
    cfg = LoopConfig(confidence=0.5, show=False)
    run(FakeCamera(4), FakeModel([0] * 4), None, cfg)
    assert list(tmp_path.iterdir()) == []


def test_ctrl_c_ends_the_loop_cleanly(tmp_path):
    cam = FakeCamera(100, interrupt_after=5)
    run(cam, FakeModel([0] * 100), None, LoopConfig(show=False))
    assert cam.released
