# Post-project engineering review (2026)

The robot was built and demonstrated in 2024 and then handed over to Tishreen University.
In 2026 the team lead revisited the design using the only surviving primary source: the
graduation report and its appendix code (`docs/project_report.pdf`, §4.3 and §8.2).
This document records what that review found, how each issue was corrected, and how
each correction was verified **without the hardware**.

**What the 2024 demo video shows** (the only record of the robot in operation):

- After a stop sign the robot stops and **stays stopped**.
- It speeds up when shown an 80 km/h sign and slows down for a 60 km/h sign.
- It stops in front of an obstacle (ultrasonic sensor) and continues once the obstacle is removed.

The first observation does not match the appendix code (R1 below), so **the firmware flashed on
demo day differed from the version printed in the report** at least in how a stop is held. The
other two are consistent with the appendix code. Findings that the video contradicts are marked
as such; the rest apply to the appendix version and could not be checked against the flashed one.

> **Evidence base.** Findings are based on the firmware in the report's appendix, transcribed
> to [`firmware/as_built_2024/`](../firmware/as_built_2024/). The code that was flashed on demo
> day may have differed in details. Every finding marked *model* is reproduced by an executable
> Python model of the firmware ([`sim/controller_model.py`](../sim/controller_model.py)) and
> pinned by a unit test; where the defect is masked by another one (R2 behind R1) only the corrected
> behaviour is tested. ⚠ marks findings that affect safety. None of the revised firmware has been run on the physical robot.

## Summary of findings

| ID | Area | Finding (as-built) | Consequence | Correction (revised) | Verified by |
|----|------|--------------------|-------------|----------------------|-------------|
| R1 ⚠ | Decision logic | `checkObstacle()` sets `isMoving = true` whenever the path is clear, in the **same** `loop()` iteration that a `"Red Light"` / `"Stop"` set it to `false` | In the appendix code a red light or stop sign never holds the robot: the halt is overwritten before `followLine()` runs. **The demo video contradicts this for the stop sign**, so the flashed firmware handled it differently; the appendix code is wrong as documented | Separate state for each stop cause; priority-ordered mode selection | model + `test_red_light_stop_is_overwritten…`, `test_red_light_is_latched_until_green` |
| R2 ⚠ | Decision logic | `"SL x"` also sets `isMoving = true` | A speed-limit sign seen while waiting at a red light would release the robot (masked by R1 in the as-built code) | Speed commands only update the speed | code review + `test_red_light_is_latched_until_green` |
| R3 ⚠ | Speed mapping | PC maps km/h→PWM with `70 + (v−50)·185/70`, designed for 50–120 km/h but the detector has classes 10–40 | 10 and 20 km/h give **negative** PWM (−35, −9): direction pins select reverse; 30 and 40 give 17 and 43, below the ≈70 duty needed to move | PC sends the sign value; Arduino maps the full class range 10–120 onto the moving band and rejects anything else (table below) | model + `test_low_speed_limits_map_to_negative_pwm`, `test_both_motors_stay_in_the_moving_band…` |
| R4 | Motor balance | Left duty is multiplied by `clipration = 1.19`, then `map(…, 0, 304, 0, 255)` (×0.839) | Net gain 1.19 × 255/304 = **0.998**: the calibration has no effect | Base duty drives the stronger right motor in [70, 214]; left = 1.19 × base, which tops out at 255 | model + `test_left_calibration_factor_cancels_out`, `test_motor_balance_boosts…` |
| R5 | Ultrasonic | `pulseIn()` without a timeout | With no echo it blocks for up to 1 s per loop and returns 0, which reads as an obstacle at 0 cm | 25 ms timeout (≈4 m range). No echo means "nothing in range" while driving, but a latched obstacle is released only by a reading >15 cm or 10 silent readings in a row (fail-safe: very close, soft or angled objects and a broken wire also give no echo) | model + `test_missing_echo_…`, `test_latched_obstacle_survives_short_echo_dropouts` |
| R6 | Ultrasonic | Single 10 cm threshold | Stop/go chattering when an obstacle sits near 10 cm | Hysteresis: stop at ≤10 cm, release at >15 cm | model + `test_single_threshold_chatters_near_10_cm`, `test_obstacle_release_uses_hysteresis` |
| R7 ⚠ | Safety | No link supervision | If the PC, Wi-Fi or ESP fails, the robot keeps driving at the last speed and ignores all signs | PC heartbeat `HB` every 500 ms; robot stops after 1.5 s of silence | model + `test_link_loss_stops_the_robot`, scenario test |
| R8 | Vision → link | A UDP packet for **every box above 0.8 confidence in every frame** | ~20 messages/s per visible sign; one-frame misdetections reach the robot as commands | Top-1 detection, confirmed over 3 consecutive frames, sent on change (×3 against UDP loss) and re-sent every 500 ms while still in view, so a fully lost command is recovered | `tests/test_vision_pipeline.py` |
| R9 | ESP8266 | Echoes `"UDP packet contents: …"` on the same UART it uses to forward the command | The Arduino receives every command twice, once wrapped in debug text | Forward the payload only | code review |
| R10 | ESP8266 | `incomingPacket[255]` written when a packet is 255 bytes long | One-byte buffer overflow | Bounded read into a 64-byte buffer | code review |
| R11 | Arduino memory | Unbounded `String` concatenation of serial input on a 2 KB-SRAM MCU | Heap fragmentation on long or garbled input | Fixed 32-byte line buffer; an overlong line is dropped entirely, up to its newline | code review |
| R12 | Stop-sign semantics | `"Stop"` handled like a red light (latched until green) | The robot waits for a green light that never comes. **Confirmed by the video**: after a stop sign it stays stopped | Stop for 3 s, resume, ignore the same sign for 5 s | model + `test_stop_sign_dwells_then_resumes…` |
| R13 | Python | `if name == "main"`, import of a non-existent `send_data`, file `send_udb.py`, hard-coded model path and class list | Did not run from a fresh clone | Package `vision/`, validated CLI arguments, class names read from the weights | tests, run from a fresh clone |
| R14 | Documentation | Comments `// Turn right` on a branch that pivots left, and `// both sensors on white` on the both-on-black branch | Misleading for maintenance | Comments corrected in the revised sketch | code review |
| R15 | Report §4.3 | Motor sizing (see below) | Correct conclusion, wrong reasoning and arithmetic | Corrected derivation below | analysis |
| R16 | Report §5.4 | Dataset named as GTSDB | The trained classes (traffic lights, 10 and 110 km/h) are not in GTSDB; the model was trained on Kaggle `pkdarabi/cardetection` | README states the actual dataset | team lead |

The combined effect of R1, R3 and R7 **in the appendix version** is visible in one simulated drive
(the video shows the flashed firmware did hold the stop sign, see above):

![As-built vs revised controller on the same scripted drive](figures/scenario_as_built_vs_revised.png)

*Simulation with the two firmware models ([`sim/scenario.py`](../sim/scenario.py)), not hardware data.
The as-built robot drives through the red light, reverses after the 20 km/h sign (and keeps
reversing through the stop sign) and keeps going after the PC crashes. The revised robot holds still in every grey window.*

## R3: speed-limit to PWM mapping

| Sign (km/h) | 2024: value sent by the PC | 2024 effect | Revised: left / right PWM |
|---:|---:|---|---:|
| 10 | −35 | reverse | 83 / 70 |
| 20 | −9 | reverse | 99 / 83 |
| 30 | 17 | below the ≈70 dead-band, no motion | 114 / 96 |
| 40 | 43 | below the dead-band, no motion | 130 / 109 |
| 50 | 70 | forward | 145 / 122 |
| 60 | 96 | forward | 161 / 135 |
| 70 | 122 | forward | 177 / 149 |
| 80 | 149 | forward | 193 / 162 |
| 90 | 175 | forward | 208 / 175 |
| 100 | 202 | forward | 224 / 188 |
| 110 | 228 | forward | 239 / 201 |
| 120 | 255 | forward | 255 / 214 |

Revised map: `base = 70 + (v − 10) · (214 − 70) / (120 − 10)` for the right motor and
`left = min(255, round(1.19 · base))`. 70 is the lowest duty that moved the robot in 2024 and
1.19 the left/right ratio measured then; both must be re-identified on new hardware. PWM sets
duty cycle, not speed: the robot has no wheel encoders, so the speed limit is enforced
open-loop (see Limitations in the README).

## R15: motor torque sizing

The report sizes the motors with `T = μ·m·g·r`, using μk = 0.3 (running) and μs = tan 31° = 0.6
(start, from a tilt test), giving 0.098 N·m and 0.197 N·m (1.97 kg·cm) for the robot.
It then concludes that two motors of 0.5 kg·cm (total 1.0 kg·cm) are "more than required".

Two problems:

1. **Arithmetic.** 1.0 kg·cm < 1.97 kg·cm, so by the report's own criterion the minimum-torque
   motors would *not* be sufficient.
2. **Model.** For a wheel that rolls without slipping, `μ·m·g·r` is the **traction limit**
   (the largest wheel torque the floor can react before the wheel spins). It is not the torque
   needed to move the robot. The tilt test measures that limit.

The required torque per motor (two driven wheels, flat floor) is

```
τ_req = (r / 2) · (m·a + C_rr·m·g)     (wheel and rotor inertia neglected)
```

From the report's own numbers, `μk·g·m·r = 0.098 N·m` gives `m·r ≈ 0.033 kg·m`.
With an assumed rolling-resistance coefficient C_rr ≈ 0.02 and a design acceleration of
0.5 m/s² (both assumptions, not measured):

```
τ_req ≈ 0.033 / 2 · (0.5 + 0.02 · 9.81) ≈ 0.012 N·m ≈ 0.12 kg·cm per motor
```

That is well below the 0.5–1 kg·cm of a TT gear motor, so the report's *conclusion* (TT motors
are sufficient) holds, with a margin of about 4×. The traction limit (≈1 kg·cm per wheel)
confirms that the wheels will not spin under full motor torque.

## Trade-off introduced by the revision

Multi-frame confirmation (R8) suppresses single-frame misdetections but delays reactions. The
weakest classes are the traffic lights: per-frame red-light recall is ≈ 0.70 in the 2024 run
(normalized confusion matrix) and 0.75 (validation) / 0.65 (test) in the 2026 reproduction. If
frames were independent, the expected wait for 3 consecutive red-light detections at p = 0.70 is
`1/p + 1/p² + 1/p³ ≈ 6.4` frames ≈ 0.32 s at 20 FPS; at p = 0.65 it is ≈ 7.5 frames ≈ 0.38 s. Real misdetections are correlated across frames (lighting, angle), so this is optimistic.
The fix belongs in the model (more traffic-light data), not in a lower confirmation count.

## What was not reviewed

- The kinematic derivation in report §3.4: its equations are embedded as images and were not
  re-derived here.
- Electrical design (power budget, L298N voltage drop, grounding): no measurements survive.
