"""Executable Python models of the Arduino controller firmware.

Two models of one control loop iteration (``loop()`` on the Arduino):

* ``as_built_step``  - faithful model of firmware/as_built_2024 (the robot that was
  demonstrated in 2024), including its defects. Integer arithmetic follows
  Arduino/C semantics (truncation toward zero, ``map()`` with long division).
* ``revised_step``   - specification of firmware/revised: a priority-ordered state
  machine with obstacle hysteresis, latched red light, stop-sign dwell, link
  watchdog and a speed-limit -> PWM mapping valid for every trained class.

Both are pure functions ``(state, inputs) -> (new_state, MotorCommand)`` over
frozen dataclasses, so scenarios are reproducible and unit-testable without the
hardware. The C++ firmware must be kept in sync with this file by hand; the
constants below carry the same names as the ``#define`` values in the sketch.

Motor commands are signed: a negative value means the H-bridge direction pins
select reverse.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

# --------------------------------------------------------------------------- shared


@dataclass(frozen=True)
class Inputs:
    """Sensor readings and serial lines seen during one loop iteration."""

    t_ms: int
    left_ir: bool  # True = sensor over the black line
    right_ir: bool
    distance_cm: float | None  # None = no ultrasonic echo received
    lines: tuple[str, ...] = field(default_factory=tuple)


@dataclass(frozen=True)
class MotorCommand:
    left: int
    right: int
    mode: str


def _c_trunc_div(a: int, b: int) -> int:
    """C integer division (truncates toward zero)."""
    return int(a / b)


def _arduino_map(x: int, in_min: int, in_max: int, out_min: int, out_max: int) -> int:
    return _c_trunc_div((x - in_min) * (out_max - out_min), in_max - in_min) + out_min


def _round_half_up(x: float) -> int:
    """Matches ``(int)(x + 0.5f)`` used in the firmware for non-negative x."""
    return math.floor(x + 0.5)


# --------------------------------------------------------------------------- as-built 2024

AS_BUILT_CALIBRATION = 1.19  # "clipration" in the sketch
AS_BUILT_OBSTACLE_CM = 10.0


def as_built_speed_to_pwm(speed_limit: int) -> int:
    """The PC-side conversion in the 2024 detect_traffic_signs.py (km/h -> PWM)."""
    return int(70 + (speed_limit - 50) * (255 - 70) / (120 - 50))


AS_BUILT_PWM_TABLE: dict[int, int] = {v: as_built_speed_to_pwm(v) for v in range(10, 121, 10)}


@dataclass(frozen=True)
class AsBuiltState:
    current_speed: int = 0
    is_moving: bool = True
    motors: tuple[int, int] = (0, 0)


def _as_built_set_motors(is_moving: bool, left: int, right: int) -> tuple[int, int]:
    if not is_moving:
        left, right = 0, 0
    left = int(left * AS_BUILT_CALIBRATION)
    left = _arduino_map(left, 0, 304, 0, 255)
    return left, right


def _arduino_to_int(text: str) -> int:
    """String.toInt(): leading optional sign and digits, 0 if none."""
    digits = ""
    for i, ch in enumerate(text.strip()):
        if ch.isdigit() or (i == 0 and ch in "+-"):
            digits += ch
        else:
            break
    try:
        return int(digits)
    except ValueError:
        return 0


def as_built_step(state: AsBuiltState, inputs: Inputs) -> tuple[AsBuiltState, MotorCommand]:
    speed, moving, motors = state.current_speed, state.is_moving, state.motors

    # receiveSpeedLimit() -> processReceivedData()
    for raw in inputs.lines:
        data = raw.strip()
        if data.startswith("SL "):
            speed, moving = _arduino_to_int(data[3:]), True
        elif data in ("Stop", "Red Light"):
            moving = False
            motors = _as_built_set_motors(moving, 0, 0)
        elif data == "Green Light":
            moving = True

    # checkObstacle(): pulseIn() returns 0 on timeout, so "no echo" reads as 0 cm.
    distance = inputs.distance_cm if inputs.distance_cm is not None else 0.0
    if distance <= AS_BUILT_OBSTACLE_CM:
        moving = False
        motors = _as_built_set_motors(moving, 0, 0)
    elif not moving:
        moving = True  # defect: also cancels a red-light / stop-sign halt

    # followLine()
    if moving:
        if not inputs.left_ir and not inputs.right_ir:
            motors = _as_built_set_motors(moving, speed, speed)
        elif inputs.left_ir and not inputs.right_ir:
            motors = _as_built_set_motors(moving, 0, speed)
        elif not inputs.left_ir and inputs.right_ir:
            motors = _as_built_set_motors(moving, speed, 0)
        else:
            motors = _as_built_set_motors(moving, 0, 0)

    new_state = AsBuiltState(current_speed=speed, is_moving=moving, motors=motors)
    return new_state, MotorCommand(left=motors[0], right=motors[1], mode="AS_BUILT")


# --------------------------------------------------------------------------- revised

SPEED_LIMIT_MIN = 10  # smallest speed-limit class the detector knows
SPEED_LIMIT_MAX = 120
PWM_MIN_MOVING = 70  # 2024 design value: lowest duty that still moves the robot
PWM_MAX = 255
MOTOR_BALANCE = 1.19  # left/right speed ratio identified in 2024 (left motor weaker)
PWM_BASE_MAX = math.floor(PWM_MAX / MOTOR_BALANCE)  # 214: keeps the boosted left motor <= 255
OBSTACLE_STOP_CM = 10.0
OBSTACLE_CLEAR_CM = 15.0  # hysteresis band prevents stop/go chattering at ~10 cm
STOP_DWELL_MS = 3000
STOP_COOLDOWN_MS = 5000  # ignore the same stop sign while it is still in view
LINK_TIMEOUT_MS = 1500  # vision PC sends a keep-alive every 500 ms
NO_ECHO_CLEAR_COUNT = 10  # consecutive no-echo readings needed to release an obstacle
SPEED_MAX_DIGITS = 3


def speed_limit_to_pwm(speed_limit: int) -> int | None:
    """Affine map of [10, 120] km/h (sign classes) onto the base PWM band [70, 214].

    The base PWM drives the stronger right motor; the weaker left motor gets
    ``base * MOTOR_BALANCE`` (see ``balance_left``), which tops out at 255. So both
    motors stay inside the band where the TT motors actually turn, for every
    class, and the map is monotonic. Returns None outside the trained classes.
    """
    if not SPEED_LIMIT_MIN <= speed_limit <= SPEED_LIMIT_MAX:
        return None
    span = (PWM_BASE_MAX - PWM_MIN_MOVING) / (SPEED_LIMIT_MAX - SPEED_LIMIT_MIN)
    return _round_half_up(PWM_MIN_MOVING + (speed_limit - SPEED_LIMIT_MIN) * span)


@dataclass(frozen=True)
class RevisedState:
    pwm: int | None = None  # None until the first valid speed limit
    red_hold: bool = False
    stop_until_ms: int = -1
    stop_cooldown_until_ms: int = -1
    obstacle: bool = False
    no_echo_count: int = 0
    last_rx_ms: int | None = None


def _parse_speed(data: str) -> int | None:
    payload = data[3:].lstrip(" ")
    if not (payload.isascii() and payload.isdigit()) or len(payload) > SPEED_MAX_DIGITS:
        return None
    return speed_limit_to_pwm(int(payload))


def _apply_line(state: RevisedState, data: str, t_ms: int) -> RevisedState:
    """Return the state after one serial line; invalid lines leave it untouched."""
    if data.startswith("SL "):
        pwm = _parse_speed(data)
        return state if pwm is None else replace(state, pwm=pwm, last_rx_ms=t_ms)
    if data == "Red Light":
        return replace(state, red_hold=True, last_rx_ms=t_ms)
    if data == "Green Light":
        return replace(state, red_hold=False, last_rx_ms=t_ms)
    if data == "Stop":
        if t_ms < state.stop_cooldown_until_ms:
            return replace(state, last_rx_ms=t_ms)
        return replace(
            state,
            stop_until_ms=t_ms + STOP_DWELL_MS,
            stop_cooldown_until_ms=t_ms + STOP_DWELL_MS + STOP_COOLDOWN_MS,
            last_rx_ms=t_ms,
        )
    if data == "HB":
        return replace(state, last_rx_ms=t_ms)
    return state


def _update_obstacle(blocked: bool, no_echo: int, distance_cm: float | None) -> tuple[bool, int]:
    """Hysteresis on distance; fail-safe on missing echoes.

    An HC-SR04 also returns no echo for objects closer than ~2 cm, soft or angled
    surfaces and a broken wire, so a latched obstacle is only released by a clear
    reading above OBSTACLE_CLEAR_CM or by NO_ECHO_CLEAR_COUNT silent readings in a row.
    """
    if distance_cm is None:
        no_echo += 1
        return (blocked and no_echo < NO_ECHO_CLEAR_COUNT), no_echo
    if distance_cm <= OBSTACLE_STOP_CM:
        return True, 0
    if blocked and distance_cm > OBSTACLE_CLEAR_CM:
        return False, 0
    return blocked, 0


def _select_mode(state: RevisedState, t_ms: int) -> str:
    """Highest-priority condition wins; only FOLLOW_LINE moves the wheels."""
    if state.last_rx_ms is None or t_ms - state.last_rx_ms > LINK_TIMEOUT_MS:
        return "LINK_LOST"
    if state.obstacle:
        return "OBSTACLE"
    if state.red_hold:
        return "RED_LIGHT"
    if t_ms < state.stop_until_ms:
        return "STOP_SIGN"
    if state.pwm is None:
        return "NO_SPEED"
    return "FOLLOW_LINE"


def balance_left(base_pwm: int) -> int:
    """PWM for the weaker left motor so both wheels turn at about the same speed."""
    return min(PWM_MAX, _round_half_up(base_pwm * MOTOR_BALANCE))


def _line_follow(base: int, left_ir: bool, right_ir: bool) -> tuple[int, int]:
    left_pwm = balance_left(base)
    if left_ir and right_ir:
        return 0, 0  # both on black: stop marker / junction
    if left_ir:
        return 0, base  # line drifted left -> pivot left
    if right_ir:
        return left_pwm, 0  # line drifted right -> pivot right
    return left_pwm, base


def revised_step(state: RevisedState, inputs: Inputs) -> tuple[RevisedState, MotorCommand]:
    for raw in inputs.lines:
        state = _apply_line(state, raw.strip(), inputs.t_ms)
    obstacle, no_echo = _update_obstacle(state.obstacle, state.no_echo_count, inputs.distance_cm)
    state = replace(state, obstacle=obstacle, no_echo_count=no_echo)

    mode = _select_mode(state, inputs.t_ms)
    if mode != "FOLLOW_LINE":
        return state, MotorCommand(left=0, right=0, mode=mode)
    assert state.pwm is not None
    left, right = _line_follow(state.pwm, inputs.left_ir, inputs.right_ir)
    return state, MotorCommand(left=left, right=right, mode=mode)
