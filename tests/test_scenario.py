"""End-to-end check: vision decision layer + link + firmware model on a scripted drive."""

from sim.scenario import MUST_STOP, run_as_built, run_revised


def window(trace, a, b):
    return [p for t, p in zip(trace.t_ms, trace.left_pwm, strict=True) if a <= t < b]


def test_revised_holds_still_in_every_must_stop_window():
    trace = run_revised()
    for a, b, name in MUST_STOP:
        assert all(p == 0 for p in window(trace, a, b)), name


def test_revised_never_commands_reverse():
    assert min(run_revised().left_pwm) >= 0


def test_revised_resumes_after_each_stop_condition():
    trace = run_revised()
    assert max(window(trace, 5_200, 6_900)) > 0  # after green light
    assert max(window(trace, 8_600, 9_900)) > 0  # after obstacle
    assert max(window(trace, 15_700, 16_000)) > 0  # after stop-sign dwell


def test_as_built_moves_during_red_light_and_reverses_on_speed_20():
    trace = run_as_built()
    assert max(window(trace, 2_150, 5_000)) > 0
    assert min(window(trace, 10_000, 11_000)) < 0


def test_as_built_keeps_driving_after_pc_crash():
    assert all(p != 0 for p in window(run_as_built(), 17_500, 19_000))
