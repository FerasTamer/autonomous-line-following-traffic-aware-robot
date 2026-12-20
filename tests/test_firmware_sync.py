"""Guards that the revised C++ firmware and its Python model share their constants."""

import re
from pathlib import Path

import pytest

from sim import controller_model as model

SKETCH = Path(__file__).parents[1] / "firmware/revised/arduino_controller/arduino_controller.ino"
SHARED = [
    "SPEED_LIMIT_MIN",
    "SPEED_LIMIT_MAX",
    "PWM_MIN_MOVING",
    "PWM_MAX",
    "PWM_BASE_MAX",
    "MOTOR_BALANCE",
    "OBSTACLE_STOP_CM",
    "OBSTACLE_CLEAR_CM",
    "STOP_DWELL_MS",
    "STOP_COOLDOWN_MS",
    "LINK_TIMEOUT_MS",
    "NO_ECHO_CLEAR_COUNT",
    "SPEED_MAX_DIGITS",
]


def firmware_defines() -> dict[str, float]:
    pattern = re.compile(r"^#define\s+(\w+)\s+([0-9.]+)(?:f|UL)?\b", re.MULTILINE)
    return {name: float(value) for name, value in pattern.findall(SKETCH.read_text())}


@pytest.mark.parametrize("name", SHARED)
def test_constant_matches_python_model(name):
    defines = firmware_defines()
    assert name in defines, f"{name} missing from the sketch"
    assert defines[name] == pytest.approx(float(getattr(model, name)))
