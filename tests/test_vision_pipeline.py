"""Tests for the vision-side decision layer (no camera, model or GPU needed)."""

import socket

import pytest

from vision.debounce import DebounceState, update
from vision.detector import Detection, pick_best
from vision.main import build_parser, main, validate
from vision.protocol import HEARTBEAT, command_for_label, keepalive_command
from vision.udp_communication import CommandLink


class TestProtocol:
    @pytest.mark.parametrize(
        "label,cmd",
        [
            ("Speed Limit 60", "SL 60"),
            ("Speed Limit 10", "SL 10"),
            ("Red Light", "Red Light"),
            ("Green Light", "Green Light"),
            ("Stop", "Stop"),
        ],
    )
    def test_maps_every_class_kind_to_a_firmware_command(self, label, cmd):
        assert command_for_label(label) == cmd

    @pytest.mark.parametrize("label", ["Speed Limit", "Speed Limit fast", "Yield", ""])
    def test_unknown_labels_produce_no_command(self, label):
        assert command_for_label(label) is None

    def test_heartbeat_token(self):
        assert HEARTBEAT == "HB"


class TestPickBest:
    def test_returns_highest_confidence_above_threshold(self):
        dets = [Detection("Stop", 0.85), Detection("Red Light", 0.95), Detection("Speed Limit 30", 0.5)]
        assert pick_best(dets, threshold=0.8) == Detection("Red Light", 0.95)

    def test_returns_none_when_nothing_passes(self):
        assert pick_best([Detection("Stop", 0.79)], threshold=0.8) is None
        assert pick_best([], threshold=0.8) is None


def feed(labels, **kw):
    state, events = DebounceState(), []
    for label in labels:
        state, event = update(state, label, **kw)
        events.append(event)
    return state, events


class TestDebounce:
    def test_requires_consecutive_frames_before_confirming(self):
        _, events = feed(["Stop", "Stop", "Stop"], confirm_frames=3)
        assert events == [None, None, "Stop"]

    def test_flicker_resets_the_count(self):
        _, events = feed(["Stop", "Red Light", "Stop", "Stop"], confirm_frames=3)
        assert events == [None, None, None, None]

    def test_emits_once_while_the_sign_stays_in_view(self):
        _, events = feed(["Stop"] * 10, confirm_frames=3)
        assert events.count("Stop") == 1

    def test_same_sign_is_emitted_again_after_leaving_view(self):
        labels = ["Stop"] * 3 + [None] * 5 + ["Stop"] * 3
        _, events = feed(labels, confirm_frames=3, release_frames=5)
        assert events.count("Stop") == 2

    def test_short_dropout_does_not_re_emit(self):
        labels = ["Stop"] * 3 + [None] * 2 + ["Stop"] * 3
        _, events = feed(labels, confirm_frames=3, release_frames=5)
        assert events.count("Stop") == 1

    def test_change_of_sign_is_emitted(self):
        _, events = feed(["Red Light"] * 3 + ["Green Light"] * 3, confirm_frames=3)
        assert [e for e in events if e] == ["Red Light", "Green Light"]

    def test_state_is_immutable(self):
        state = DebounceState()
        new_state, _ = update(state, "Stop")
        assert state == DebounceState() and new_state != state


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


@pytest.fixture
def receiver():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(1.0)
    yield sock
    sock.close()


def drain(sock):
    out = []
    sock.settimeout(0.2)
    try:
        while True:
            out.append(sock.recv(64).decode())
    except TimeoutError:
        return out


@pytest.mark.integration
class TestCommandLink:
    def test_command_is_sent_repeated_and_newline_free(self, receiver):
        port = receiver.getsockname()[1]
        with CommandLink("127.0.0.1", port, repeats=3, clock=FakeClock()) as link:
            link.send_command("SL 60")
        assert drain(receiver) == ["SL 60"] * 3

    def test_heartbeat_only_when_interval_elapsed(self, receiver):
        port = receiver.getsockname()[1]
        clock = FakeClock()
        with CommandLink("127.0.0.1", port, heartbeat_s=0.5, clock=clock) as link:
            link.tick()  # first tick sends immediately
            clock.t = 0.3
            link.tick()  # too early
            clock.t = 0.6
            link.tick()
        assert drain(receiver) == ["HB", "HB"]

    def test_rejects_invalid_port(self):
        with pytest.raises(ValueError):
            CommandLink("127.0.0.1", 70000)


class TestKeepalive:
    def test_resends_the_sign_still_in_view(self):
        assert keepalive_command("Red Light") == "Red Light"
        assert keepalive_command("Speed Limit 30") == "SL 30"

    def test_falls_back_to_heartbeat(self):
        assert keepalive_command(None) == HEARTBEAT
        assert keepalive_command("Yield") == HEARTBEAT

    def test_rejects_non_ascii_digits(self):
        assert command_for_label("Speed Limit \u0666\u0660") is None


@pytest.mark.integration
def test_lost_red_light_is_recovered_by_the_keepalive(receiver):
    port = receiver.getsockname()[1]
    clock = FakeClock()
    with CommandLink("127.0.0.1", port, heartbeat_s=0.5, clock=clock) as link:
        link.send_command("Red Light")
        drain(receiver)  # pretend all three copies were lost
        clock.t = 0.5
        link.tick(keepalive_command("Red Light"))
    assert drain(receiver) == ["Red Light"]


class TestCliValidation:
    @pytest.fixture
    def weights(self, tmp_path):
        path = tmp_path / "best.pt"
        path.write_bytes(b"")
        return str(path)

    def parse(self, *argv):
        return build_parser().parse_args(list(argv))

    def test_valid_arguments(self, weights):
        assert validate(self.parse("--weights", weights)) is None

    @pytest.mark.parametrize(
        "extra",
        [["--conf", "0"], ["--conf", "1.5"], ["--port", "0"], ["--port", "70000"], ["--confirm-frames", "0"]],
    )
    def test_rejects_bad_values(self, weights, extra):
        assert validate(self.parse("--weights", weights, *extra)) is not None

    def test_missing_weights(self, tmp_path):
        assert "not found" in validate(self.parse("--weights", str(tmp_path / "nope.pt")))

    def test_main_returns_2_without_importing_ultralytics(self, tmp_path):
        assert main(["--weights", str(tmp_path / "nope.pt")]) == 2
