"""Text protocol between the vision PC and the robot (via the ESP8266 bridge).

The PC reports *what it saw*; the Arduino owns the actuator mapping
(speed limit -> PWM). See firmware/revised/arduino_controller.
"""

from __future__ import annotations

HEARTBEAT = "HB"
PASS_THROUGH = frozenset({"Red Light", "Green Light", "Stop"})
SPEED_PREFIX = "Speed Limit "


def command_for_label(label: str) -> str | None:
    """Translate a detector class name into a firmware command, or None."""
    if label in PASS_THROUGH:
        return label
    if label.startswith(SPEED_PREFIX):
        value = label[len(SPEED_PREFIX) :].strip()
        return f"SL {value}" if value.isascii() and value.isdigit() else None
    return None


def keepalive_command(confirmed_label: str | None) -> str:
    """What to send when the link is idle: the sign still in view, else a heartbeat.

    Re-sending the confirmed sign every keep-alive period means a command lost
    on the UDP link is recovered within one period, not never (all commands are
    idempotent on the robot).
    """
    command = command_for_label(confirmed_label) if confirmed_label else None
    return command or HEARTBEAT
