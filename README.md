# Autonomous Line-Following, Traffic-Aware Mobile Robot

A differential-drive robot that follows a line, stops for obstacles and obeys traffic signs
(speed limits, traffic lights, stop) recognised by a YOLOv8 detector running on a PC and
sent to the robot over Wi-Fi. Graduation project, B.Sc. Mechatronics Engineering, Tishreen
University (Latakia, Syria), 2024. Supervisor: Dr. Ali Zaher.

<p align="center">
  <img src="docs/figures/robot_assembled.jpg" width="48%" alt="Assembled robot with the phone camera mounted on top">
  <img src="docs/figures/val_predictions_2024.jpg" width="48%" alt="YOLOv8 detections on validation images, 2024 run">
</p>

**Demo video (2024):** [Google Drive](https://drive.google.com/drive/folders/1vMGX5TfRs2384wXu1sm_jTR0j1IooBUe) ·
**Full report:** [`docs/project_report.pdf`](docs/project_report.pdf) ·
**2026 engineering review:** [`docs/engineering_review.md`](docs/engineering_review.md)

## Team and my role

Team of four: Haidara Samer Ibrahim, Hussein Abdul Hakim Turab, **Feras Ayman Tamer**, Ali Emil Ibrahim.

I was the **team lead and system architect**. I chose the hardware and software stack and the
system architecture, designed the PC→ESP8266→Arduino communication (UDP over Wi-Fi, then UART),
built the YOLOv8 traffic-sign pipeline (training on Google Colab and real-time integration), and
drew the system and software flowcharts the team implemented. I also coordinated and verified
the integration of the subsystems. In 2026 I carried out the post-project review and the
revisions in this repository.

## What is in this repository, and how old it is

| Part | Status |
|------|--------|
| Robot hardware, wiring, CAD, demo video | **2024**, as built. The robot was handed to the university. |
| [`firmware/as_built_2024/`](firmware/as_built_2024/) | **2024** Arduino + ESP8266 code, transcribed from the report appendix. Kept unchanged as a record. |
| Training curves, confusion matrix, sample detections | **2024**, from the original training run (figures from the report). |
| [`docs/engineering_review.md`](docs/engineering_review.md) | **2026** review of the 2024 design: 16 findings, 4 of them safety-relevant. |
| [`firmware/revised/`](firmware/revised/), [`vision/`](vision/), [`sim/`](sim/), [`tests/`](tests/) | **2026** corrected firmware and vision pipeline, with an executable firmware model and 87 tests. **Not run on the robot**, which is no longer available. |
| [`training/train_yolov8_colab.ipynb`](training/train_yolov8_colab.ipynb) | **2026** reproduction of the 2024 training run. The original `best.pt` was lost with the training laptop. |

## System architecture

```mermaid
flowchart LR
    subgraph PC["Vision PC (Python, RTX 3050)"]
        CAM["Phone camera<br/>(Redmi Note 12 Pro as webcam)"] --> YOLO["YOLOv8s detector<br/>15 classes, 416 px"]
        YOLO --> DEC["Decision layer<br/>top-1 · 3-frame confirm · send on change"]
        DEC --> UDP["UDP sender<br/>+ 500 ms heartbeat"]
    end
    UDP -- "Wi-Fi (laptop hotspot)<br/>UDP :4210" --> ESP["ESP8266<br/>UDP → serial bridge"]
    ESP -- "UART 115200" --> ARD["Arduino Uno<br/>mode state machine"]
    IR["2 × IR line sensors"] --> ARD
    US["HC-SR04 ultrasonic"] --> ARD
    ARD -- "PWM + direction" --> DRV["L298N H-bridge"] --> MOT["2 × TT gear motors<br/>(differential drive)"]
```

Perception runs on the PC because an Arduino Uno cannot run a CNN. The PC reports **what it
saw** (`"SL 60"`, `"Red Light"`, …) and the Arduino owns **how to act** (mode logic and PWM).
The two are joined by a one-way text protocol. A confirmed sign is sent three times, then re-sent
every 500 ms while it stays in view (in place of the heartbeat), so a command lost on the UDP link
is recovered within half a second:

| Message | Sent when | Robot action |
|---------|-----------|--------------|
| `SL <km/h>` | speed-limit sign confirmed (10–120) | set cruise duty (table in the review, R3) |
| `Red Light` | red light confirmed | hold still until `Green Light` |
| `Green Light` | green light confirmed | release the red-light hold |
| `Stop` | stop sign confirmed | stop 3 s, continue, ignore that sign for 5 s |
| `HB` | every 500 ms when no sign is in view | link alive; 1.5 s of silence stops the robot |

## Decision logic (revised firmware)

Each loop iteration selects exactly one mode. The highest-priority condition that holds wins,
and only `FOLLOW_LINE` drives the wheels:

```mermaid
flowchart LR
    A{"any valid message<br/>in the last 1.5 s?"} -- no --> A1["LINK_LOST<br/>stop"]
    A -- yes --> B{"obstacle?<br/>≤10 cm, clears >15 cm"}
    B -- yes --> B1["OBSTACLE<br/>stop"]
    B -- no --> C{"red light<br/>latched?"}
    C -- yes --> C1["RED_LIGHT<br/>stop"]
    C -- no --> D{"< 3 s since<br/>a stop sign?"}
    D -- yes --> D1["STOP_SIGN<br/>stop"]
    D -- no --> E{"speed limit<br/>received?"}
    E -- no --> E1["NO_SPEED<br/>stop"]
    E -- yes --> F["FOLLOW_LINE<br/>IR bang-bang at the set duty"]
```

| Situation | As-built 2024 (appendix code; video where available) | Revised 2026 |
|-----------|---------------------------------|--------------|
| Red light | appendix code: stop overwritten in the same loop → keeps driving (R1) | holds until green, even if the light leaves the camera's view |
| Green light | resume | releases the red-light hold only |
| Stop sign | **video:** stops and stays stopped until restarted (R12); the appendix code would not hold it (R1) | 3 s stop, then continue |
| Speed limit | **video:** speeds up for 80, slows down for 60 km/h. Appendix mapping: 10–40 km/h give reverse or stall (R3) | full 10–120 range mapped into the moving band |
| Obstacle ≤ 10 cm | stop, resume when clear; a missing echo also reads as an obstacle | stop; resume above 15 cm (hysteresis) or after 10 silent readings; overrides every sign |
| Both IR sensors on black | stop | stop (junction / stop marker) |
| Line lost (both on white) | indistinguishable from "centred" → drives straight | same: a 2-sensor limitation, see below |
| PC or Wi-Fi failure | keeps driving at the last speed | stops after 1.5 s |

The same scripted drive through both versions, simulated with the firmware models:

![As-built vs revised controller on the same drive](docs/figures/scenario_as_built_vs_revised.png)

## Hardware

| | |
|---|---|
| ![Wiring](docs/figures/wiring_fritzing.jpg) | ![Chassis CAD](docs/figures/chassis_solidworks.jpg) |
| Wiring (Fritzing) | Chassis designed in SolidWorks |

- **Controller:** Arduino Uno. **Wireless link:** ESP8266 (UDP → UART bridge).
- **Drive:** two TT gear motors (3–6 V, ≈200 rpm no-load, 0.5–1 kg·cm) on an L298N dual H-bridge, plus a castor wheel.
- **Sensing:** two digital IR reflectance sensors (line), HC-SR04 ultrasonic (obstacles), phone camera (signs).
- **Kinematics:** differential drive, `v = r(ω_R + ω_L)/2`, `ω = r(ω_R − ω_L)/L` ([report §3.4](docs/project_report.pdf), [figure](docs/figures/kinematics.png)).
- **Motor sizing:** the report's conclusion (TT motors are sufficient) holds, but its derivation does not. The corrected analysis gives ≈0.12 kg·cm required per motor ([review R15](docs/engineering_review.md#r15-motor-torque-sizing)).

## Traffic-sign detector

- **Model:** YOLOv8s (11.1 M parameters, 28.7 GFLOPs), 416 × 416 input, 100 epochs, batch 16, default Ultralytics detection augmentation, trained on Google Colab. With `optimizer=auto`, Ultralytics picks AdamW and its own learning rate (5.3·10⁻⁴), so the `lr0 = 0.01` listed in the report has no effect.
- **Dataset:** [*Traffic Signs Detection*](https://www.kaggle.com/datasets/pkdarabi/cardetection) by P. Karimi Darabi (CC BY 4.0, Roboflow export): 4,969 images split 3,530 / 801 / 638 (train / val / test), 15 classes (green/red light, stop, speed limits 10–120). *The report names GTSDB; that is incorrect (review R16).*

### Results (2024 training run, validation split)

Read from the training curves in the report (final epoch; ±0.01 reading accuracy):

| Precision | Recall | mAP@0.5 | mAP@0.5:0.95 |
|---:|---:|---:|---:|
| ≈ 0.95 | ≈ 0.90 | ≈ 0.94 | ≈ 0.83 |

Per-class recall, the diagonal of the normalized confusion matrix:

| Class | Recall | | Class | Recall |
|---|---:|---|---|---:|
| Stop | 1.00 | | Speed Limit 120 | 0.95 |
| Speed Limit 30 | 0.99 | | Speed Limit 110 | 0.94 |
| Speed Limit 70 | 0.99 | | Speed Limit 60 | 0.93 |
| Speed Limit 20 | 0.98 | | Speed Limit 50 | 0.89 |
| Speed Limit 40 | 0.98 | | Speed Limit 90 | 0.79 |
| Speed Limit 100 | 0.98 | | **Green Light** | **0.74** |
| Speed Limit 80 | 0.95 | | **Red Light** | **0.70** |

*Speed Limit 10 had no instances in the validation split, so it was never evaluated.*

The safety-relevant classes are the weakest: 25–28 % of traffic lights were missed (predicted as
background), and traffic lights also account for most background false positives. This motivated
the latched red light and the multi-frame confirmation in the revision. The full figures are in
[`docs/figures/`](docs/figures/): `training_curves_2024.jpg`, `confusion_matrix_normalized_2024.png`, `dataset_labels_2024.jpg`.

### Results (2026 reproduction)

The 2024 weights were lost, so the model was re-trained with the same dataset and hyper-parameters
([`training/train_yolov8_colab.ipynb`](training/train_yolov8_colab.ipynb), Tesla T4, 1.1 h, COCO-pretrained
`yolov8s.pt`). Raw outputs are in [`docs/results_2026/`](docs/results_2026/); figures are built by
`python -m training.plot_results`.

| Split | Images | Precision | Recall | mAP@0.5 | mAP@0.5:0.95 | Inference (T4) |
|---|---:|---:|---:|---:|---:|---:|
| validation | 801 | 0.953 | 0.927 | 0.961 | 0.828 | 3.8 ms/img |
| **test** (never seen in training or model selection) | 638 | 0.972 | 0.928 | 0.956 | 0.812 | 3.7 ms/img |

The reproduction matches the 2024 run (≈0.94 / ≈0.83 mAP), which supports the 2024 figures above:

![Training curves, 2026 reproduction vs 2024](docs/figures/training_curves_2026_repro.png)

The traffic lights remain the weakest classes, and on the held-out test split the red light is
the worst of all (recall 0.65):

![Per-class recall, 2026 reproduction](docs/figures/per_class_recall_2026_repro.png)

For a robot this is the error that matters most: a missed red light means not stopping. It is
why the revised firmware latches the red light and the vision side confirms detections over
several frames, and why more traffic-light data is the first item under future work.

### Inference speed and live test (2026, laptop)

The 2026 weights were run on the vision PC side, a laptop with an RTX 3050 Laptop GPU (4 GB) and a
Ryzen 7 4800H, using PyTorch 2.14 (CUDA 12.6) and Ultralytics 8.4. `python -m vision.benchmark`
times the full Ultralytics call (pre-processing, network, NMS) on 640×480 frames at the model's
416 px input size:

| Device | Runs | Mean | p95 | Throughput |
|---|---:|---:|---:|---:|
| RTX 3050 Laptop GPU | 300 | 10.5 ms | 11.8 ms | ≈ 95 FPS |
| Ryzen 7 4800H (CPU only) | 50 | 41.5 ms | 48.9 ms | ≈ 24 FPS |

**Live test.** The laptop has no camera, so a phone streamed its camera over Wi-Fi (IP Webcam app,
MJPEG, 1280×720). The detector ran in `--dry-run` mode, logging the commands it would send to
the robot. It was pointed at signs drawn on the laptop screen
([`docs/live_test/signs.html`](docs/live_test/signs.html), press H for the clean view).

The pictures below are not screenshots. With `--save-dir`, the program saves the frame that
triggered each command, with its own overlay. The overlay shows the detection and its
confidence, the frame rate, and the confirmed command.

![Live detection through a phone camera: the frame that triggered each command](docs/figures/live_detection_2026.jpg)

Recorded session, default settings (confidence ≥ 0.8, 3-frame confirmation): 3,501 frames in about
two minutes.

- **Correct commands.** All seven signs on the page produced the matching command, in order:
  SL 30, SL 60, SL 80, SL 120, Red Light, Green Light, Stop. The confidence was 0.88–0.96.
- **Speed.** Inference took 10.7 ms per frame on average, the same as the benchmark. The whole
  loop ran at 31–38 FPS in the seven frames shown: phone stream, inference, confirmation and
  drawing.
- **False positives: two.** At the start, before the camera was aimed at the page, it was pointed
  at a dark desk lit by a red LED. The detector confirmed "Red Light" twice. For this robot a
  false red light is the safe failure: it stops. The opposite error is the dangerous one: a real
  red light that is missed. The test split shows that one too (red-light recall 0.65, above).
- **An earlier session** was less controlled: the threshold was 0.6, and other images were shown
  besides the page. It confirmed 40 and 50 km/h five times each. These signs were not on the
  page, though some of the confirmations may have come from the other images. At the default
  0.8 threshold, neither appeared.
- **What this does and does not show.** These are drawings on a screen, filmed indoors. The test
  confirms that the whole PC-side pipeline works with the reproduced weights in real time:
  camera → YOLOv8 → confirmation → command. It is not an accuracy measurement on real road signs;
  the test-split figures above are.

### Robot-level performance

No quantitative robot-level measurements (tracking error, reaction time, UDP latency) were
recorded in 2024, and the robot is no longer available to measure. The evidence for the
integrated system is the [demo video](https://drive.google.com/drive/folders/1vMGX5TfRs2384wXu1sm_jTR0j1IooBUe),
which shows the robot, while following the line:

- changing speed with the detected sign (faster for 80 km/h, slower for 60 km/h);
- stopping at a stop sign and staying stopped;
- stopping in front of an obstacle and continuing once it is removed.

The video also shows that the firmware flashed on demo day was not identical to the appendix
code (see the [review](docs/engineering_review.md)). Claims about the revised firmware are limited to its
logic, which the model-based tests verify.

## Running it

```bash
git clone https://github.com/FerasTamer/autonomous-line-following-traffic-aware-robot.git
cd autonomous-line-following-traffic-aware-robot
python -m venv .venv && .venv/Scripts/activate     # Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt                    # Python >= 3.11

python -m pytest                                   # 92 tests: firmware model, vision logic, UDP, CLI, scenario
python -m sim.scenario                             # regenerates the as-built vs revised figure

# Live detection: download the 2026 weights (22 MB) from the release, or train them with the notebook
curl -L -o best.pt https://github.com/FerasTamer/autonomous-line-following-traffic-aware-robot/releases/download/weights-2026/best.pt
python -m vision.benchmark --weights best.pt                               # inference speed, GPU and CPU
python -m vision.main --weights best.pt --source 1 --dry-run              # camera index 1, log only
python -m vision.main --weights best.pt --source http://PHONE_IP:8080/video --dry-run --save-dir frames  # phone as camera, save triggering frames
python -m vision.main --weights best.pt --source 1 --ip 192.168.137.72    # send to the robot
```

**Firmware:** open `firmware/revised/arduino_controller/arduino_controller.ino` (Arduino Uno) and
`firmware/revised/esp8266_udp_bridge/esp8266_udp_bridge.ino` (ESP8266 core). For the ESP, first copy
`wifi_config.example.h` to `wifi_config.h` and enter the hotspot credentials (this file is git-ignored).

## Repository layout

```
docs/                 report (PDF), engineering review, figures
firmware/
  as_built_2024/      Arduino + ESP8266 code as delivered in 2024 (record, unmodified logic)
  revised/            corrected firmware (2026)
vision/               PC side: camera, YOLOv8 loop, decision layer, UDP link, CLI
sim/                  executable models of both firmware versions + closed-loop scenario
tests/                pytest suite (firmware model, vision logic, UDP integration, C++/Python sync)
training/             Colab notebook reproducing the YOLOv8 training
```

## Limitations

- **Open-loop speed.** A speed limit sets PWM duty, not wheel speed; there are no encoders, so
  actual speed varies with battery voltage and load.
- **Two-sensor line following.** Bang-bang steering on two digital sensors cannot tell "centred"
  from "line lost", and it oscillates on curves. A sensor array with PID on the line position would fix both.
- **Off-board perception.** Detection depends on the Wi-Fi link to a PC. The revision makes link loss
  safe (the robot stops) but not tolerable (the robot cannot continue).
- **Revised firmware is unvalidated on hardware.** It is verified against a model of itself, which
  checks the logic but not timing, electrical behaviour or sensor noise.

## Future work

Wheel encoders with closed-loop speed control; an IR array with PID line tracking; on-board
inference (e.g. Raspberry Pi 5 / Jetson) to remove the Wi-Fi dependency; more traffic-light
training data (the red-light recall of 0.65 on the test split is the weakest link). Related portfolio work on state estimation and path tracking:
[mobile-robot-ekf-localization](https://github.com/FerasTamer/mobile-robot-ekf-localization),
[mobile-robot-pathfinding-simulator](https://github.com/FerasTamer/mobile-robot-pathfinding-simulator).

## License

MIT (see [LICENSE](LICENSE)). The dataset is CC BY 4.0, © its author.
