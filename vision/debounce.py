"""Multi-frame confirmation of detections, with send-on-change semantics.

A sign is *confirmed* after it is the top detection for ``confirm_frames``
consecutive frames, and is emitted once. It is forgotten after
``release_frames`` consecutive frames without any detection, so the same sign
met again later is emitted again.
"""

from __future__ import annotations

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class DebounceState:
    candidate: str | None = None
    count: int = 0
    confirmed: str | None = None
    missing: int = 0


def update(
    state: DebounceState,
    label: str | None,
    confirm_frames: int = 3,
    release_frames: int = 5,
) -> tuple[DebounceState, str | None]:
    """Advance one frame. Returns the new state and a newly confirmed label, if any."""
    if label is None:
        missing = state.missing + 1
        confirmed = None if missing >= release_frames else state.confirmed
        return DebounceState(confirmed=confirmed, missing=missing), None

    count = state.count + 1 if label == state.candidate else 1
    new_state = replace(state, candidate=label, count=count, missing=0)
    if count >= confirm_frames and label != state.confirmed:
        return replace(new_state, confirmed=label), label
    return new_state, None
