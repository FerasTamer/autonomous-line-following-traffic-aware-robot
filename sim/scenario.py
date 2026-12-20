"""Closed-loop scenario: vision PC + link + Arduino firmware model, as-built vs revised.

The same scripted drive (signs in view, an obstacle, a PC crash) is fed through

* the 2024 chain: every frame with a confident detection sends a UDP message,
  speed signs are converted to PWM on the PC (detect_traffic_signs.py, 2024);
* the revised chain: vision.debounce + vision.protocol + heartbeats.

and through the matching firmware model. Run ``python -m sim.scenario`` to
regenerate docs/figures/scenario_as_built_vs_revised.png.

Assumptions (stated on the figure): 20 FPS detection, 20 ms Arduino loop, the
robot stays on the line, every confident detection is correct, no packet loss.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from sim.controller_model import (
    AsBuiltState,
    Inputs,
    RevisedState,
    as_built_speed_to_pwm,
    as_built_step,
    revised_step,
)
from vision.debounce import DebounceState, update
from vision.protocol import command_for_label, keepalive_command

LOOP_MS = 20
FRAME_MS = 50
HEARTBEAT_MS = 500
END_MS = 19_000
PC_CRASH_MS = 16_000

# (start_ms, end_ms, label) of signs in the camera's view
SIGNS = (
    (0, 1_000, "Speed Limit 60"),
    (2_000, 5_000, "Red Light"),
    (5_000, 6_000, "Green Light"),
    (10_000, 11_000, "Speed Limit 20"),
    (12_500, 13_500, "Stop"),
)
OBSTACLE = (7_000, 8_500)  # 8 cm in front of the robot
# Windows in which a correct controller must hold the robot still
MUST_STOP = (
    (2_150, 5_100, "red light"),  # until green is confirmed (3 frames)
    (7_000, 8_500, "obstacle"),
    (12_650, 15_600, "stop sign"),  # 3 s dwell
    (17_500, END_MS, "PC lost"),
)


@dataclass(frozen=True)
class Trace:
    t_ms: tuple[int, ...]
    left_pwm: tuple[int, ...]
    modes: tuple[str, ...]


def is_frame(t_ms: int) -> bool:
    """True on the first control-loop tick after a new camera frame."""
    return t_ms % FRAME_MS < LOOP_MS


def sign_at(t_ms: int) -> str | None:
    return next((label for a, b, label in SIGNS if a <= t_ms < b), None)


def distance_at(t_ms: int) -> float:
    return 8.0 if OBSTACLE[0] <= t_ms < OBSTACLE[1] else 100.0


def as_built_messages(t_ms: int) -> tuple[str, ...]:
    """2024 PC: one message per frame while a sign is visible."""
    if not is_frame(t_ms) or t_ms >= PC_CRASH_MS:
        return ()
    label = sign_at(t_ms)
    if label is None:
        return ()
    if label.startswith("Speed"):
        return (f"SL {as_built_speed_to_pwm(int(label.split()[2]))}",)
    return (label,)


def run_as_built() -> Trace:
    state, ts, pwm, modes = AsBuiltState(), [], [], []
    for t in range(0, END_MS, LOOP_MS):
        inputs = Inputs(t, False, False, distance_at(t), as_built_messages(t))
        state, cmd = as_built_step(state, inputs)
        ts.append(t)
        pwm.append(cmd.left)
        modes.append(cmd.mode)
    return Trace(tuple(ts), tuple(pwm), tuple(modes))


def run_revised() -> Trace:
    robot, vision = RevisedState(), DebounceState()
    last_hb, ts, pwm, modes = -HEARTBEAT_MS, [], [], []
    for t in range(0, END_MS, LOOP_MS):
        lines: list[str] = []
        if t < PC_CRASH_MS and is_frame(t):
            vision, event = update(vision, sign_at(t))
            command = command_for_label(event) if event else None
            if command:
                lines.append(command)
            if command:
                last_hb = t
            elif t - last_hb >= HEARTBEAT_MS:
                lines.append(keepalive_command(vision.confirmed))
                last_hb = t
        robot, cmd = revised_step(robot, Inputs(t, False, False, distance_at(t), tuple(lines)))
        ts.append(t)
        pwm.append(cmd.left)
        modes.append(cmd.mode)
    return Trace(tuple(ts), tuple(pwm), tuple(modes))


# --------------------------------------------------------------------------- figure

BLUE, ORANGE = "#257de0", "#f47230"  # categorical slots 1-2 (validated default palette)
TEXT, TEXT_2, GRID, BAND = "#191919", "#666666", "#e6e6e6", "#f1f1f1"


def plot(as_built: Trace, revised: Trace, out: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(11, 4.6), dpi=150)
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)
    for spine in ("left", "bottom"):
        ax.spines[spine].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)

    for a, b, name in MUST_STOP:
        ax.axvspan(a / 1000, b / 1000, color=BAND, zorder=0)
        ax.text(
            (a + b) / 2000, 272, f"must stop:\n{name}", ha="center", va="bottom", fontsize=8, color=TEXT_2
        )
    for a, _, label in SIGNS:
        ax.annotate(label, (a / 1000, -60), fontsize=8, color=TEXT_2, rotation=0, ha="left")
    ax.annotate("PC crash", (PC_CRASH_MS / 1000, -60), fontsize=8, color=TEXT_2)

    t_a = [t / 1000 for t in as_built.t_ms]
    t_r = [t / 1000 for t in revised.t_ms]
    ax.step(t_a, as_built.left_pwm, where="post", color=ORANGE, linewidth=1.2, label="As-built 2024")
    ax.step(t_r, revised.left_pwm, where="post", color=BLUE, linewidth=2, label="Revised")
    ax.axhline(0, color=TEXT_2, linewidth=0.8)

    ax.set_xlim(0, END_MS / 1000)
    ax.set_ylim(-70, 310)
    ax.set_xlabel("time (s)", color=TEXT, fontsize=10)
    ax.set_ylabel("left motor command (PWM, signed)", color=TEXT, fontsize=10)
    ax.legend(loc="upper right", bbox_to_anchor=(1.0, 0.86), frameon=False, fontsize=9, labelcolor=TEXT)
    ax.set_title(
        "Same drive through both controller versions — simulated with the firmware models",
        loc="left",
        fontsize=11,
        color=TEXT,
    )
    fig.text(
        0.01,
        0.01,
        "Simulation, not hardware data. Assumes 20 FPS detection, 20 ms control loop, robot on the line, "
        "correct detections, no packet loss. Negative = H-bridge set to reverse.",
        fontsize=7.5,
        color=TEXT_2,
    )
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)


def main() -> None:
    out = Path(__file__).parents[1] / "docs/figures/scenario_as_built_vs_revised.png"
    plot(run_as_built(), run_revised(), out)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
