import pytest

from vision.benchmark import summarize


def test_summarize_converts_to_milliseconds_and_fps():
    stats = summarize("cpu", [0.010, 0.020, 0.030])
    assert stats.mean_ms == pytest.approx(20.0)
    assert stats.p50_ms == pytest.approx(20.0)
    assert stats.fps == pytest.approx(50.0)
    assert stats.runs == 3


def test_summarize_rejects_empty_timings():
    with pytest.raises(ValueError):
        summarize("cpu", [])
