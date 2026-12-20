"""Behavioural tests for the Python models of the Arduino controller.

The as-built tests document defects of the 2024 firmware (they pass because the
model reproduces the defect). The revised tests specify the corrected behaviour
implemented in firmware/revised/arduino_controller/arduino_controller.ino.
"""

import pytest

from sim.controller_model import (
    AS_BUILT_PWM_TABLE,
    PWM_MIN_MOVING,
    AsBuiltState,
    Inputs,
    RevisedState,
    as_built_speed_to_pwm,
    as_built_step,
    revised_step,
    speed_limit_to_pwm,
)

ON_TRACK = {"left_ir": False, "right_ir": False}  # both sensors over white background
FAR = 100.0  # cm, no obstacle


def run_as_built(steps):
    state = AsBuiltState()
    cmd = None
    for inputs in steps:
        state, cmd = as_built_step(state, inputs)
    return state, cmd


def run_revised(steps):
    state = RevisedState()
    cmd = None
    for inputs in steps:
        state, cmd = revised_step(state, inputs)
    return state, cmd


# --------------------------------------------------------------------------- as-built


class TestAsBuiltDefects:
    def test_red_light_stop_is_overwritten_when_path_is_clear(self):
        _, cmd = run_as_built(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 96",), **ON_TRACK),
                Inputs(t_ms=10, distance_cm=FAR, lines=("Red Light",), **ON_TRACK),
                Inputs(t_ms=20, distance_cm=FAR, **ON_TRACK),
            ]
        )
        assert cmd.left > 0 and cmd.right > 0, "as-built robot drives through a red light"

    def test_low_speed_limits_map_to_negative_pwm(self):
        assert as_built_speed_to_pwm(10) == -35
        assert as_built_speed_to_pwm(20) == -9
        assert as_built_speed_to_pwm(50) == 70
        assert as_built_speed_to_pwm(120) == 255

    def test_negative_pwm_reverses_the_motors(self):
        _, cmd = run_as_built([Inputs(t_ms=0, distance_cm=FAR, lines=("SL -35",), **ON_TRACK)])
        assert cmd.left < 0 and cmd.right < 0

    def test_left_calibration_factor_cancels_out(self):
        for pwm in (70, 96, 149, 202, 255):
            _, cmd = run_as_built([Inputs(t_ms=0, distance_cm=FAR, lines=(f"SL {pwm}",), **ON_TRACK)])
            assert abs(cmd.left - cmd.right) <= 1

    def test_missing_echo_is_treated_as_an_obstacle(self):
        _, cmd = run_as_built([Inputs(t_ms=0, distance_cm=None, lines=("SL 96",), **ON_TRACK)])
        assert (cmd.left, cmd.right) == (0, 0)

    def test_single_threshold_chatters_near_10_cm(self):
        state, cmds = AsBuiltState(), []
        for i, d in enumerate([9.9, 10.1, 9.9, 10.1]):
            state, cmd = as_built_step(
                state, Inputs(t_ms=i * 20, distance_cm=d, lines=("SL 96",), **ON_TRACK)
            )
            cmds.append(cmd.left > 0)
        assert cmds == [False, True, False, True]

    def test_pwm_table_covers_all_speed_classes(self):
        assert sorted(AS_BUILT_PWM_TABLE) == [10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120]


# --------------------------------------------------------------------------- revised


class TestSpeedMapping:
    @pytest.mark.parametrize("limit,pwm", [(10, 70), (120, 214), (60, 135)])
    def test_maps_full_class_range_onto_base_pwm_band(self, limit, pwm):
        assert speed_limit_to_pwm(limit) == pwm

    def test_mapping_is_strictly_increasing(self):
        values = [speed_limit_to_pwm(v) for v in range(10, 121, 10)]
        assert values == sorted(set(values))

    @pytest.mark.parametrize("bad", [0, 5, 130, -10])
    def test_rejects_out_of_range_limits(self, bad):
        assert speed_limit_to_pwm(bad) is None


class TestRevisedController:
    def test_stays_still_until_a_speed_limit_is_received(self):
        _, cmd = run_revised([Inputs(t_ms=0, distance_cm=FAR, lines=("HB",), **ON_TRACK)])
        assert (cmd.left, cmd.right) == (0, 0)
        assert cmd.mode == "NO_SPEED"

    def test_drives_forward_on_track_after_speed_limit(self):
        _, cmd = run_revised([Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK)])
        assert cmd.mode == "FOLLOW_LINE"
        assert cmd.left > 0 and cmd.right > 0

    def test_red_light_is_latched_until_green(self):
        state, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=100, distance_cm=FAR, lines=("Red Light",), **ON_TRACK),
                Inputs(t_ms=200, distance_cm=FAR, lines=("HB",), **ON_TRACK),
                Inputs(t_ms=300, distance_cm=FAR, lines=("SL 80",), **ON_TRACK),
            ]
        )
        assert cmd.mode == "RED_LIGHT"
        assert (cmd.left, cmd.right) == (0, 0)
        state, cmd = revised_step(
            state, Inputs(t_ms=400, distance_cm=FAR, lines=("Green Light",), **ON_TRACK)
        )
        assert cmd.mode == "FOLLOW_LINE"
        assert cmd.right == speed_limit_to_pwm(80)  # the newer limit is kept

    def test_obstacle_has_priority_over_green_light(self):
        _, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=100, distance_cm=8.0, lines=("Green Light",), **ON_TRACK),
            ]
        )
        assert cmd.mode == "OBSTACLE"

    def test_obstacle_release_uses_hysteresis(self):
        state, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=100, distance_cm=9.0, **ON_TRACK),
                Inputs(t_ms=150, distance_cm=12.0, lines=("HB",), **ON_TRACK),
            ]
        )
        assert cmd.mode == "OBSTACLE", "12 cm is inside the hysteresis band"
        _, cmd = revised_step(state, Inputs(t_ms=200, distance_cm=20.0, **ON_TRACK))
        assert cmd.mode == "FOLLOW_LINE"

    def test_latched_obstacle_survives_short_echo_dropouts(self):
        steps = [
            Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
            Inputs(t_ms=20, distance_cm=5.0, **ON_TRACK),
        ]
        steps += [Inputs(t_ms=40 + 20 * i, distance_cm=None, **ON_TRACK) for i in range(9)]
        state, cmd = run_revised(steps)
        assert cmd.mode == "OBSTACLE", "9 silent readings must not release the obstacle"
        _, cmd = revised_step(state, Inputs(t_ms=300, distance_cm=None, **ON_TRACK))
        assert cmd.mode == "FOLLOW_LINE", "the 10th silent reading releases it"

    def test_missing_echo_means_nothing_in_range(self):
        _, cmd = run_revised([Inputs(t_ms=0, distance_cm=None, lines=("SL 60",), **ON_TRACK)])
        assert cmd.mode == "FOLLOW_LINE"

    def test_stop_sign_dwells_then_resumes_and_ignores_repeats_during_cooldown(self):
        state, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=100, distance_cm=FAR, lines=("Stop",), **ON_TRACK),
                Inputs(t_ms=1000, distance_cm=FAR, lines=("HB",), **ON_TRACK),
            ]
        )
        assert cmd.mode == "STOP_SIGN"
        state, cmd = revised_step(state, Inputs(t_ms=3200, distance_cm=FAR, lines=("HB",), **ON_TRACK))
        assert cmd.mode == "FOLLOW_LINE"
        state, cmd = revised_step(state, Inputs(t_ms=3300, distance_cm=FAR, lines=("Stop",), **ON_TRACK))
        assert cmd.mode == "FOLLOW_LINE", "same stop sign still in view must not re-trigger"

    def test_link_loss_stops_the_robot(self):
        _, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=1600, distance_cm=FAR, **ON_TRACK),
            ]
        )
        assert cmd.mode == "LINK_LOST"
        assert (cmd.left, cmd.right) == (0, 0)

    def test_heartbeat_keeps_the_link_alive(self):
        _, cmd = run_revised(
            [Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK)]
            + [Inputs(t_ms=t, distance_cm=FAR, lines=("HB",), **ON_TRACK) for t in range(500, 5001, 500)]
        )
        assert cmd.mode == "FOLLOW_LINE"

    @pytest.mark.parametrize(
        "left_ir,right_ir,expect",
        [(True, False, "left_slower"), (False, True, "right_slower"), (True, True, "halt")],
    )
    def test_line_following_rules(self, left_ir, right_ir, expect):
        _, cmd = run_revised(
            [Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), left_ir=left_ir, right_ir=right_ir)]
        )
        if expect == "left_slower":
            assert cmd.left == 0 and cmd.right > 0
        elif expect == "right_slower":
            assert cmd.right == 0 and cmd.left > 0
        else:
            assert (cmd.left, cmd.right) == (0, 0)

    def test_motor_balance_boosts_the_weaker_left_motor_within_limits(self):
        _, cmd = run_revised([Inputs(t_ms=0, distance_cm=FAR, lines=("SL 120",), **ON_TRACK)])
        assert (cmd.left, cmd.right) == (255, 214)

    def test_both_motors_stay_in_the_moving_band_for_every_class(self):
        for v in range(10, 121, 10):
            _, cmd = run_revised([Inputs(t_ms=0, distance_cm=FAR, lines=(f"SL {v}",), **ON_TRACK)])
            assert PWM_MIN_MOVING <= cmd.right <= cmd.left <= 255, v

    @pytest.mark.parametrize(
        "line,ok", [("SL 60", True), ("SL  60", True), ("SL 0060", False), ("SL \u00b2", False)]
    )
    def test_speed_payload_parsing(self, line, ok):
        _, cmd = run_revised([Inputs(t_ms=0, distance_cm=FAR, lines=(line,), **ON_TRACK)])
        assert (cmd.mode == "FOLLOW_LINE") is ok

    def test_malformed_and_unknown_lines_are_ignored_but_refresh_nothing(self):
        state, cmd = run_revised(
            [
                Inputs(t_ms=0, distance_cm=FAR, lines=("SL 60",), **ON_TRACK),
                Inputs(t_ms=100, distance_cm=FAR, lines=("SL abc", "SL 500", "hello"), **ON_TRACK),
            ]
        )
        assert cmd.right == speed_limit_to_pwm(60)
        _, cmd = revised_step(state, Inputs(t_ms=1601, distance_cm=FAR, **ON_TRACK))
        assert cmd.mode == "LINK_LOST", "invalid lines must not count as link activity"
