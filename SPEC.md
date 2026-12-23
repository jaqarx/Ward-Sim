# Ward Sim — Specification (draft v0.4)

Status: **M1–M2 built; M3 in progress** (tracer-bullet: thin end-to-end slices, every device not yet owned is mocked; see section 14.1).

Changes since v0.4 (built in v0.1 of the code): `drive`/`teleop` use linear/angular for all drive types; replay runs in the browser on a timeline fetched from the server; the virtual camera defaults to 640×360 so it can render in real time.

Changes since v0.3: hardware parts list for a 3D-printed Ackermann chassis (section 2.1), Pico 2 low-level controller, IMU + encoders + ToF + bump switch, first task = roam without crashing, decisions table.

Changes since v0.2: the project is now an **end-to-end autonomy research toolkit**: collect driving data → curate → train a planner → control the robot → evaluate. Car-like (Ackermann) steering. Ward's real hardware is taken from the `jaqarx/Ward` repo. Lidar is optional until a model is chosen. Added: odometry, calibration, a dataset pipeline, training, evaluation, deployment with shadow mode, and a closed-loop simulator.

## 1. Vision

Build a small version of a production self-driving stack (data engine → learned planner → controller → fleet-style evaluation) on a Raspberry Pi robot, and use it to **learn how autonomous robots work end to end**.

```
 drive Ward by remote ──► logs (segments) ──► curate + label ──► dataset ──► train planner
          ▲                                                                       │
          │                                                                       ▼
   disengagements ◄── autonomous / shadow mode ◄── controller ◄── trajectory ◄── planner (on laptop or Pi)
          │                                                                       ▲
          └──────────────► evaluation: on logs (open loop) + in simulator (closed loop)
```

The toolkit has four parts:

| Part | What it is |
|---|---|
| **ward-agent** | Software on Ward's Pi 5: sensors, actuators, safety, on-robot logging, API |
| **Sim server + web UI** | Runs locally: live control, replay, log library, simulator, evaluation dashboards |
| **Learning pipeline** | Python/PyTorch: dataset builder, training, evaluation, model export |
| **protocol** | Shared package: message, manifest and segment schemas, used by all of the above |

### Design principles

- **Robot-agnostic.** Robots describe themselves in a manifest (section 5). Ward is the first robot, not a special case.
- **Everything is logged, everything can be replayed.** Data recorded on the real robot and in the simulator use the same segment format, so models train and evaluate on either.
- **Modular, so you can study each stage.** Perception, planner and controller are swappable plugins with fixed interfaces. That lets you compare a modular pipeline with an end-to-end model.
- **Safety first on real hardware.** Heartbeat dead-man switch, speed limits, estop, and any human input taking over (section 10.4).

### Non-goals for v1

- Running ROS 2 (our own protocol, using ROS conventions so a bridge can be added later).
- Multi-robot fleets, cloud training, or access from outside localhost.
- Photorealistic simulation.

## 2. Ward today and planned

What exists in `jaqarx/Ward` (as of commit `e4f0841`):

| Part | Detail |
|---|---|
| Compute | Raspberry Pi 5, Raspberry Pi OS 64-bit |
| Camera | Camera Module 3 via `picamera2`, currently 960×720 RGB888 |
| Servo driver | PCA9685 (16 ch) via `adafruit_servokit` |
| Servos | ch0 head pan (neutral 90°), ch1 head tilt (neutral 130°), ch2 left ear, ch3 right ear (SG90) |
| Behavior | OpenCV Haar face detection; head follows the face with a P-controller (`KP = 0.015`); ears happy/sad |

Planned (decided in review):

| Part | Decision |
|---|---|
| Chassis | **Phase 1: ELEGOO V4 skid-steer base (section 2.2). Phase 2: custom 3D-printed, car-like (Ackermann) steering** |
| Drive | Two rear gear motors with built-in encoders (section 2.1) |
| Low-level controller | **Arduino UNO + SmartCar shield from the ELEGOO kit** in phase 1 (Pico 2 optional later), over USB: counts encoders, runs wheel-speed PID, enforces the motor watchdog |
| Odometry | IMU + wheel encoders, fused into an ego pose |
| Obstacle sensing | Camera (main) + a front multizone ToF depth sensor (safety + training labels) |
| LiDAR | Not for now; the format and simulator still support 3D dual-return lidar |
| Head | **Locked forward while driving**; angles still logged every frame |
| Mic, speaker, eye lights | Planned; logged, not used by the planner in v1 |
| Training machine | NVIDIA RTX PRO 5000 (Blackwell, 48 GB); needs a PyTorch build with CUDA 12.8 or newer |

### 2.1 Hardware shopping list (proposed)

Ward weighs roughly 1–1.5 kg with the Pi, battery and head, and drives indoors at up to about 0.5 m/s. Prices are rough; check availability before ordering.

| Need | Recommended | Why | Alternatives |
|---|---|---|---|
| **Drive motors (×2, rear)** | **JGA25-370 gear motor with Hall quadrature encoder**, 12 V rating, ~280 rpm (~$12–15 each) | Encoder built in, so it doubles as the wheel encoder. Run at 7.4 V (2S battery) it gives ~170 rpm, or **~0.55 m/s with 65 mm wheels**: a good indoor speed. Two motors avoid printing a differential and give left/right wheel speeds (extra yaw information). | N20 micro gear motors with encoder (smaller, weaker, fine if Ward ends up < 1 kg) |
| **Motor driver** | **Cytron MDD3A** (dual, 3 A per channel, 4–16 V) (~$8) | Handles JGA25 stall current with margin; simple PWM inputs | TB6612FNG (1.2 A continuous: OK for N20, marginal for JGA25) |
| **Steering servo** | **Digital metal-gear servo, ~20 kg·cm (e.g. DS3218)** (~$15) | SG90s (like the ears) are too weak and imprecise for steering. A digital servo with little slop gives **repeatable steering**, which matters because steering angle is a training label | MG996R (cheaper, more slop), MG90S (only if very light) |
| **Low-level controller** | **Raspberry Pi Pico 2** (~$5) | Encoder counting is thousands of edges per second per wheel, which Python on the Pi can miss. The Pico counts them in hardware (PIO), runs the wheel PID, and **cuts the motors itself if the Pi stops talking** (a second safety layer) | Pi 5 GPIO only, using one encoder channel (lower resolution) |
| **IMU** | **BNO085 breakout (e.g. Adafruit 4754)** (~$25) | Does sensor fusion on the chip and outputs orientation directly, so yaw rate and heading are reliable from day one. Connect it to the **Pico** (or the Pi via UART/SPI), because BNO08x over I2C is known to be flaky on Raspberry Pi | **ICM-20948** (~$15, raw 9-axis data; do the fusion yourself: better for learning, more work) |
| **Front depth sensor** | **VL53L5CX 8×8 multizone ToF** (~$20) | Cheap 64-zone depth up to ~4 m. Gives a hardware emergency brake and **free depth/obstacle labels** for training the camera model | 2–3 × VL53L1X single-zone ToF |
| **Bump switch(es)** | Micro limit switches behind a printed front bumper (~$3) | Logs real collisions as labels: what you want the planner to never do | IMU deceleration spike only |
| **Battery** | 2S (7.4 V) Li-ion 18650 pack with BMS, or 2S LiPo, ~3000 mAh+ | Enough for motors + Pi 5 for 45–60 min | 3S if you choose 12 V-class speed |
| **Pi power** | **5 V 5 A buck converter** (e.g. Pololu D36V50F5) | The Pi 5 throttles or warns below 5 A when USB devices draw power. Keep it on its own rail from the motors | Official 27 W supply only when on the bench |
| **Servo power** | 6 V 3 A+ BEC/UBEC to the PCA9685 V+ rail | Steering + head + ear servos together can draw several amps briefly | |
| **Wheels** | 65 mm rubber wheels that fit the 4 mm D-shaft of the JGA25 | Grip and a known circumference for odometry | Printed hubs with O-ring tires |
| Physical estop | Latching mushroom switch cutting motor power | Hardware stop independent of all software | |

**Reusing existing parts instead of designing everything:**
- **Steering knuckles and tie rods**: spare parts for 1/16–1/10 RC cars (e.g. WLtoys 144001/124019 or Traxxas spares) are cheap and already have correct Ackermann geometry. Mount them on a printed frame.
- **Open-source printable cars**: the *OpenRC* project (Daniel Norée) and DonkeyCar-community chassis are 3D-printable RC car designs. You can take the front steering assembly or the whole platform and adapt it to Ward's body.
- **LEGO Technic steering parts** are a fast way to prototype geometry before printing.
- **Keep the PCA9685** for the steering servo (ch4) and the head/ears (ch0–3). Drive motors go through the motor driver controlled by the Pico.

```
Pi 5 ──USB──► Pico 2 ──PWM/DIR──► MDD3A ──► 2× JGA25 motors
  │             ▲  └── encoders (PIO), BNO085 (UART/SPI), bump switches
  │             └── watchdog: stop if no command from the Pi for 300 ms
  ├──I2C──► PCA9685 ──► steering servo (ch4), head pan/tilt (ch0–1), ears (ch2–3)
  ├──I2C──► VL53L5CX (front ToF)
  └──CSI──► Camera Module 3
```

### 2.2 Starting from the ELEGOO Smart Robot Car Kit V4.0 (owned)

Contents below are from general knowledge of this kit; **confirm against the parts in the box** (board markings).

| Kit part | Reuse? | Role in Ward |
|---|---|---|
| 4WD acrylic chassis + 4 × TT gear motors (yellow, ~1:48, 3–6 V, **no encoders**) | **Yes, phase 1** | Drive base. It's **skid-steer** (turns by running the left and right sides at different speeds), not car-like. Later: keep two TT motors as rear drive under a printed Ackermann front |
| 65 mm wheels | **Yes** | Known circumference for odometry |
| Arduino UNO R3 + SmartCar shield (TB6612 motor driver, MPU6050 IMU) | **Yes** | **Becomes the low-level controller in place of the Pico** (no new purchase): motor driver, IMU reading, watchdog, talks to the Pi over USB serial. Moving to a Pico 2 later is optional |
| MPU6050 (6-axis IMU) | **Yes, instead of BNO085 for now** | Gyro yaw rate fused with the encoders. No magnetometer, so heading drifts slowly. Fine for short-horizon trajectory labels |
| HC-SR04 ultrasonic + SG90 servo | **Yes** | Front distance: emergency brake + obstacle labels until a ToF sensor is added. Fix the servo facing forward, or remove it |
| Line-tracking module (3 × IR, facing down) | **Optional** | Repurpose as a **cliff/edge sensor** (stop at stairs or table edges) |
| ESP32 camera module | No (keep spare) | Camera Module 3 on the Pi is far better; could serve as a low-res rear camera later |
| IR remote + receiver | Optional | Backup manual stop |
| 7.4 V Li-ion battery pack + charger | **Yes** | Main battery; check capacity, as runtime with the Pi 5 may be short |

**What the kit is missing:**
1. **Wheel encoders**: either swap in TT motors with built-in Hall encoders (same size and mounts, ~$5–10 each) or add slotted-disk optical speed sensors (~$5 per set; needs TT motors with a shaft out the back). Only the two motors whose wheels you measure need them (one per side).
2. **5 V 5 A buck converter** to run the Pi 5 off the 7.4 V pack (the kit's power isn't built for a Pi 5).
3. For Ackermann later: a **steering servo** (DS3218/MG996R) and a printed front steering assembly.

**Phased plan:**
- **Phase 1 (kit as-is, about $20 of parts):** Elegoo base, skid-steer, UNO as the low-level controller, MPU6050 + encoders, ultrasonic bumper, Pi 5 + Camera Module 3 + Ward's head on top. **Start collecting data and testing the whole pipeline.**
- **Phase 2 (printed Ackermann):** remove the front TT motors, add a printed steering assembly + servo; keep the rear TT (or upgrade to JGA25 encoder motors), the UNO and the sensors.

The software supports both: `kinematics.type` in the manifest is `skid_steer` or `ackermann`, the controller and simulator pick the matching model, and planner trajectories are the same either way. Note that turn-in-place trajectories from skid-steer data aren't drivable by an Ackermann robot, so datasets record `kinematics.type` and can filter on it.

## 3. Architecture

```
┌──────────────────────────── Browser (localhost:8000) ────────────────────────────┐
│  Live · Replay · Library · Datasets · Training · Evaluation · Simulator · Robots │
└───────────────▲──────────────────────────────────────────────────┬──────────────┘
                │ WebSocket + REST                                 │
┌───────────────┴──────────────────────────────────────────────────▼──────────────┐
│                         Sim server (Python, FastAPI)                            │
│  Robot registry · Command dispatcher · Recorder · Log sync · Replay engine      │
│  Driver runtime (planner + controller plugins, offboard)                        │
│  Simulator (virtual robots + world) · Job runner (dataset builds, training, eval)│
│  Link layer: IP (USB-net / Wi-Fi) | BLE | Loopback                              │
└──────────────────────────────────┬──────────────────────────────────────────────┘
                                   │ Robot Protocol (section 6)
┌──────────────────────────────────▼──────────────────────────────────────────────┐
│ ward-agent (Pi 5, FastAPI): drivers (camera, PCA9685, IMU, encoder, lidar, audio)│
│ safety supervisor · mode manager · onboard driver runtime · segment logger       │
└─────────────────────────────────────────────────────────────────────────────────┘
```

### Tech stack

| Layer | Choice |
|---|---|
| Sim server, ward-agent | Python 3.11+, FastAPI, uvicorn, pydantic v2 |
| Frontend | Vite + React + TypeScript; three.js for 3D (point clouds, bird's-eye view, sim world) |
| Learning | PyTorch, torchvision; ONNX export; ONNX Runtime on the Pi 5 |
| Closed-loop simulator | MuJoCo (Python bindings): fast, runs on CPU, has cameras and ray casting for a virtual lidar |
| Robot hardware | `picamera2`, `adafruit_servokit`, IMU driver (TBD), `gpiozero` for encoders |
| Data formats | JSON / JSONL (metadata, events), JPEG (camera), PCD binary (lidar), WAV (audio), Parquet (dataset indexes) |
| Experiment tracking | Local `runs/` folders (config, metrics, checkpoints) + TensorBoard; MLflow later if needed |
| Tests | pytest, vitest, Playwright smoke test |

## 4. Coordinate frames and calibration

Follows ROS REP-103/105 conventions, so the math matches textbooks and papers.

| Frame | Definition |
|---|---|
| `base_link` | Robot body, origin at the **center of the rear axle** (standard for car-like robots); x forward, y left, z up |
| `camera` | Optical frame of Camera Module 3 (z forward, x right, y down); pose relative to `base_link` depends on head pan/tilt |
| `head` | Pan/tilt joint; transform comes from logged servo angles plus a calibrated offset |
| `lidar` | Lidar sensor frame |
| `odom` | Smooth local frame that drifts slowly, from IMU + encoder |

Calibration tools (`tools/calibrate`):
- **Camera intrinsics**: checkerboard capture through the UI, then OpenCV calibration (focal length, principal point, distortion).
- **Camera extrinsics** (camera → head → base_link): measured offsets plus an optional checkerboard-on-floor step.
- **Steering**: maps servo PWM to steering angle; sets max steering angle and wheelbase.
- **Throttle**: maps PWM to speed using the encoder.

Calibrations are versioned files (`calib/ward-01/<date>.json`). Each segment copies the calibration it was recorded with into `assets/config/`.

## 5. Robot manifest

Each robot serves `GET /v1/robot`. The UI, command forms, recorder and dataset builder are all driven by it.

```json
{
  "protocol": "robot-protocol/1",
  "robot": { "id": "ward-01", "name": "Ward", "kind": "rabbit", "agent_version": "0.1.0", "hardware": "rpi5" },
  "kinematics": { "type": "ackermann", "wheelbase_m": 0.17, "max_steer_rad": 0.45, "max_speed_mps": 1.0 },
  "sensors": [
    { "id": "cam_front", "type": "camera", "model": "rpi-camera-module-3", "mount": "head",
      "config": { "width": 1280, "height": 720, "fps": 15, "encoding": "jpeg", "quality": 80 } },
    { "id": "imu", "type": "imu", "config": { "rate_hz": 100 } },
    { "id": "wheel_enc", "type": "encoder", "config": { "ticks_per_m": 0 } },
    { "id": "mic", "type": "microphone", "config": { "sample_rate": 16000, "channels": 1 } }
  ],
  "actuators": [
    { "id": "drive", "type": "ackermann_drive", "channels": { "steering": 4, "throttle": 5 } },
    { "id": "head", "type": "pan_tilt", "channels": { "pan": 0, "tilt": 1 }, "neutral_deg": { "pan": 90, "tilt": 130 } },
    { "id": "ears", "type": "servo_pair", "channels": { "left": 2, "right": 3 }, "poses": ["happy", "neutral", "sad"] },
    { "id": "eyes", "type": "lights", "count": 2, "color": "rgb" },
    { "id": "speaker", "type": "speaker" }
  ],
  "behaviors": [ { "id": "face_tracking", "description": "Existing Haar-cascade head tracking" } ],
  "modes": [ "idle", "manual", "shadow", "autonomous" ],
  "commands": [ { "name": "drive", "params_schema": { } } ],
  "links": [ "usb_net", "wifi", "ble" ]
}
```

All values shown (resolution, fps, channel numbers, wheelbase) are **defaults that can be changed** with `configure`; nothing is hardcoded in the sim.

## 6. Robot Protocol

### 6.1 Approach

Our own protocol, using ROS 2's ideas and message shapes:
- **Topics** (continuous streams: camera, imu, odometry, state) → WebSocket telemetry
- **Services** (request/response: info, configure, logs) → REST
- **Actions** (long-running work with progress and cancel: follow a trajectory, play a sound) → commands with `progress`, `result`, `cancel`
- Data shapes mirror `geometry_msgs/Twist`, `ackermann_msgs/AckermannDrive`, `nav_msgs/Path`, `sensor_msgs/Imu`, `sensor_msgs/CompressedImage`, `sensor_msgs/PointCloud2`.

### 6.2 ward-agent API (FastAPI: REST + WebSocket)

| Method | Path | Purpose |
|---|---|---|
| GET | `/v1/robot` | Manifest |
| GET | `/v1/health` | Battery, CPU temp, throttling, disk, uptime |
| GET / PUT | `/v1/config[/{id}]` | Read or change sensor and actuator settings |
| GET | `/v1/calibration` | Active calibration |
| GET | `/v1/segments?since=…` | List on-robot segments |
| GET | `/v1/segments/{id}` / `/archive` | Segment manifest / `.tar` download (resumable) |
| GET / PUT | `/v1/models` | List or upload planner models for onboard driving |
| POST | `/v1/commands` | Send one command (scripting) |
| WS | `/v1/stream` | Commands, acks, telemetry, events, heartbeat |

REST is for one-off requests. WebSocket is for low-latency commands and streamed telemetry; bulky data goes in binary frames (JSON header + raw JPEG/PCD/PCM bytes).

### 6.3 Message envelope

```json
{ "v": 1, "kind": "command", "id": "c-000123", "t_ns": 1766422620033000000,
  "name": "drive", "params": { "steering": 0.1, "speed": 0.4 } }
```

`kind`: `hello` · `subscribe` · `command` · `ack` · `progress` · `result` · `cancel` · `telemetry` · `event` · `heartbeat` · `error`

- Handshake with `hello` (protocol version, manifest hash, clock-sync ping). Clock offset and round-trip time are measured continuously and logged.
- **Heartbeat** every 200 ms from the controlling side. **After 500 ms without one, Ward stops the drive motor and centers the steering.**

### 6.4 Links

| Link | How | Carries |
|---|---|---|
| **USB (default)** | Pi 5 as a **USB Ethernet gadget** plugged straight into the laptop; the same REST + WebSocket API over it | Everything, full rate |
| **Wi-Fi** | Same API over the LAN, mDNS `_ward._tcp` | Everything; camera rate can drop automatically |
| **BLE** | GATT command (write) + telemetry (notify) characteristics, same JSON envelope in chunks | Commands, state, events only; no camera/lidar/audio, no log sync |
| **Loopback** | In-process connection to a simulated robot | Everything |

## 7. Commands

Generic (every robot): `ping`, `stop`, `estop`, `configure`, `subscribe`, `record`, `set_mode`.

Ward:

| name | params | notes |
|---|---|---|
| `drive` | `linear` (m/s), `angular` (rad/s), `duration_ms` | Single command. Twist-style for every drive type: an Ackermann robot converts `angular` to a steering angle (δ = atan(ω·L/v)) and cannot turn in place |
| `teleop` | `linear`, `angular` | 20 Hz stream from keyboard or gamepad; stops when the stream stops. **This is the human driving signal used as labels.** |
| `follow_trajectory` | `path`: list of `{x, y, yaw, v, t}` in `base_link`, `controller` | Action; how the planner drives |
| `head` | `pan_deg`, `tilt_deg` or `preset` (`forward`/`neutral`) | Locked to `forward` in shadow and autonomous modes |
| `ears` | `pose` (`happy`/`neutral`/`sad`) or angles | |
| `eyes` | `color`, `brightness`, `pattern`, `which` | |
| `play_sound` | `asset` or uploaded clip, `volume` | Action |
| `set_mode` | `idle` / `manual` / `shadow` / `autonomous` | See section 10.3 |
| `behavior` | `id` (e.g. `face_tracking`), `enabled`, params | Existing face tracking stays available as a behavior |

New commands are added by defining one pydantic class on the robot; the schema is published in the manifest and the UI builds its form from it.

## 8. Data: log segments

### 8.1 Segment folder

```
library/ward-01/2026-12-22/seg_20261222T165700Z_0001/
  segment.json                 # manifest: metadata, list of assets, tags, quality flags
  events.jsonl                 # time-ordered events (commands, state, mode changes, interventions…)
  assets/
    camera/cam_front/  000000.jpg …  index.jsonl   # t_ns, file, exposure, focus, head pan/tilt
    lidar/<id>/        000000.pcd …  index.jsonl   # only if a lidar is fitted (or simulated)
    imu/imu.jsonl                                  # high-rate IMU samples
    odometry/odom.jsonl                            # fused ego pose + velocity, 50 Hz
    controls/controls.jsonl                        # applied steering/throttle at actuator rate
    audio/mic/ 000.wav …  index.jsonl
    planner/predictions.jsonl                      # model output in shadow/autonomous modes
    logs/ ward-agent.log  sim.log
    config/ robot_manifest.json  sensors.json  calibration.json  model.json
    metrics/ metrics.json  timeseries.jsonl
    outputs/                                       # derived results (detections, auto-labels…)
```

`segment.json` gets these additional fields compared with v0.2: `mode_summary` (seconds in each mode), `interventions` (count), `model` (id/version if a planner was running), `world` (sim world id if recorded in simulation), `tags`, `quality` (`unreviewed`/`good`/`bad`), and `split_hint`.

Rules from v0.2 still apply: about 30 s segments (configurable), `.partial` folders while recording, `complete: false` after a crash, sha256 checksums, `previous`/`next` links within a session.

**3D lidar points** (PCD v0.7 binary): `x y z` (float32, m, sensor frame), `intensity` (float32), `depth` (float32, range in m), `return_id` (uint8, **0 = first/strongest, 1 = second**), `ring` (uint16), `t_offset_ns` (uint32). Both returns go in one file.

### 8.2 Ego motion (needed for training labels)

The planner learns to output **future trajectories**. The label for a frame is "where Ward actually went over the next N seconds", so the logs need a good ego pose. In order of preference:

1. **Wheel encoder + IMU** fused with an EKF (recommended; parts cost roughly $20–30).
2. **Visual odometry** from the camera (no extra hardware, less accurate; a good research exercise in its own right).
3. **Dead reckoning from commanded steering and speed** with a kinematic bicycle model (fallback; noticeably inaccurate).

`odometry/odom.jsonl` records which source was used. The simulator logs the exact pose as ground truth.

### 8.3 Logging locations

- **Ward always logs** to its own storage (circular buffer with a disk cap).
- **The sim logs** live sessions and all simulator runs.
- **Log sync:** over USB or Wi-Fi the sim lists Ward's segments, downloads the missing ones (resumable, checksum-checked) and files them in the library.

## 9. Learning pipeline

### 9.1 Curation and labelling (in the UI)

- **Library view:** filter by robot, date, source (real/sim), mode, tags, quality, interventions, model version.
- **Review:** mark segments or time ranges as good or bad; trim; tag (e.g. `hallway`, `turn_left`, `obstacle`, `night`); add notes.
- **Labels from driving:** your remote-control inputs and the resulting ego trajectory **are** the labels (imitation learning). Interventions in shadow and autonomous modes are logged as a separate, especially valuable kind of event.
- **Auto-labelling hooks:** plugins that write to `outputs/` (e.g. an offline object detector), for richer supervision later.

### 9.2 Dataset builder

A declarative spec produces a versioned dataset:

```yaml
name: ward-drive-v1
sources: { robot: ward-01, quality: good, modes: [manual], include_sim: false }
inputs:
  camera: { id: cam_front, history: 4, stride_s: 0.1, resize: [320, 180] }
  ego_state: [speed, steering, yaw_rate]
  depth: { id: tof_front }    # optional: 8×8 ToF as an extra input or auxiliary target
  command: none               # v1 task is free roaming; later: route_intent or goal point
target:
  trajectory: { horizon_s: 2.0, step_s: 0.2, frame: base_link }   # 10 future waypoints (x, y, yaw)
aux_targets: [collision_within_1s, free_space_ahead]              # from bump switch / ToF
exclude: [within_2s_before_collision]                             # don't imitate the human crashing
split: { by: session, val: 0.15, test: 0.15, seed: 0 }            # split by session to avoid leakage
```

### 9.2a First task: roam without crashing

**Task:** Ward keeps driving around indoor spaces and avoids obstacles (walls, furniture, feet, boxes). There's no destination; the goal is moving smoothly without collisions.

- **Data collection:** you drive Ward around varied rooms by remote. Include deliberate near-misses and recoveries: steer toward an obstacle, then away. Recovery data is what stops imitation-learned models from drifting into trouble.
- **Labels:** future ego trajectory (from odometry); `collision` events (bump switch / IMU spike); free-space depth from the ToF sensor; your interventions.
- **Planner output:** a 2 s trajectory, plus optionally a collision-risk score used to slow down.
- **Classical baseline:** ToF + camera-based floor segmentation → pick the steering arc with the most free space ("vector field histogram"-style). Gives an honest reference for the learned model.
- **Success metrics:** distance and time between collisions/interventions, collisions per 10 min, average speed, smoothness (steering rate, jerk), share of the room covered.

Output: `datasets/<name>/<version>/` with a Parquet index (one row per sample, pointing at segment assets rather than copying them), the spec, statistics, and a hash of the source segments so it can be reproduced.

### 9.3 Training

- `ward-train --dataset ward-drive-v1 --model <name> --config <yaml>`, run from the CLI or started from the UI (local job runner, live loss curves).
- **Baseline models** to start from and compare:
  1. **Behavior cloning, direct control:** CNN (ResNet-18/MobileNetV3) → steering + speed. The simplest end-to-end baseline.
  2. **Waypoint planner:** CNN + ego state + route intent → future trajectory (x, y, yaw at each step). **The main target**: separating planning from control the way modern driving stacks do.
  3. **Modular baseline:** a classical pipeline (e.g. floor/lane segmentation → geometric path) to compare against the learned models.
- Each run is saved to `runs/<id>/` with config, dataset version, git hash, metrics, checkpoints, and an exported `model.onnx` plus `model.json` (inputs, outputs, normalization, frames).

### 9.4 Evaluation

| Kind | Where | Metrics |
|---|---|---|
| **Open loop** | Held-out log segments | ADE/FDE at 0.5/1/2 s, heading error, steering MAE, broken down by tag (turns, straights…) |
| **Closed loop** | Simulator (section 11) | Route completion, collisions, off-track time, interventions per km, comfort (jerk, steering rate) |
| **On robot** | Shadow / autonomous segments | Model vs. human trajectory agreement (shadow), disengagements per minute (autonomous) |

Visualizations in the UI: predicted vs. actual trajectory **projected onto the camera image** (uses calibration) and in a bird's-eye view; per-frame error timeline; leaderboard comparing runs on the same eval set.

## 10. Driving: planner → controller → actuators

### 10.1 Interfaces

```python
class Planner(Protocol):      # learned or classical
    def plan(self, obs: Observation) -> Trajectory: ...          # Trajectory in base_link, with timestamps

class Controller(Protocol):   # turns a trajectory into actuator commands
    def step(self, traj: Trajectory, state: EgoState, dt: float) -> AckermannCmd: ...
```

The same interfaces run **offboard** (laptop: Ward streams the camera, the laptop plans and sends `follow_trajectory`) or **onboard** (ONNX Runtime on the Pi 5). Start offboard for quick iteration, then move onboard and measure latency.

### 10.2 Controllers

- **Pure pursuit** (default): steering from a look-ahead point on the trajectory; PID for speed.
- **Stanley** (alternative).
- **MPC** (later, research).
- **Direct**: passes model steering and speed straight through (for baseline 1).

Controller parameters (look-ahead distance, gains, limits) live in config and are logged with each segment.

### 10.3 Modes

| Mode | Who drives | Planner | Logged |
|---|---|---|---|
| `manual` | You (teleop) | off | Data collection |
| `shadow` | You (teleop) | **runs and logs predictions, does not drive** | Compares model vs. human without risk |
| `autonomous` | Planner + controller | drives | Any human input = **intervention** (logged, control goes back to you) |
| `idle` | nobody | off | Motors disabled |

### 10.4 Safety (enforced by ward-agent, not the sim)

- Heartbeat dead-man switch (500 ms), estop (Space key in the UI, plus an optional physical button on Ward).
- Speed and steering limits per mode (autonomous speed capped low by default).
- Any teleop input in autonomous mode takes over at once.
- A stale trajectory (older than 300 ms) makes Ward slow down to a stop.
- Lidar emergency brake (if a lidar is fitted): stop if anything is within X m in the path.

## 11. Simulator

Two levels:

1. **Virtual robot (kinematic):** bicycle model, synthetic camera image and optional virtual lidar, runs inside the server. Used for UI and protocol development and for tests. Same API as ward-agent.
2. **Closed-loop world (MuJoCo):** procedurally generated indoor rooms (walls, furniture-like boxes and cylinders, clutter, moving obstacles) defined in YAML or MJCF; Ward modelled as an Ackermann vehicle with its camera, ToF sensor and bump switch (and optional lidar) at calibrated poses. The first scenario suite is "roam for 5 minutes without crashing" across many random rooms.
   - **Scenarios:** start pose + route/goal + success conditions + random variation (lighting, textures, obstacle placement) to reduce the gap between simulation and reality.
   - **Runs** record normal segments (with exact ground-truth pose), so the same replay, dataset and evaluation tools work on them.
   - **Batch eval:** run a model against a scenario suite and get a closed-loop report.
   - **Real-to-sim (research, later):** rebuild real log segments as 3D scenes (e.g. Gaussian splatting) for closed-loop testing on real-looking data.

## 12. UI

Minimal, in the spirit of ElevenLabs (aesthetic only, not their name, logo or assets): off-white `#FAFAFA` / near-black `#0A0A0A`, neutral greys, color only for status, Inter, hairline borders, 12–16 px radius cards, pill controls, short 150–200 ms transitions, dark mode.

Left rail: **Live · Replay · Library · Datasets · Training · Evaluation · Simulator · Robots · Settings**
Top bar: robot selector, link pill (USB/Wi-Fi/BLE + latency), **mode pill** (manual/shadow/autonomous), record dot, sync status, **ESTOP** always visible.

- **Live:** camera with the planned trajectory drawn on it, bird's-eye view (odometry trail, trajectory, lidar if present), state strip (speed, steering, mode, head/ears/eyes, battery), teleop pad (keyboard/gamepad), command console with auto-generated forms.
- **Replay:** timeline with tracks for camera, controls, mode changes, interventions, predictions and events; same panels as Live; predicted vs. actual trajectory overlay.
- **Library:** browse, filter, review, tag, trim, sync from robot.
- **Datasets / Training / Evaluation:** build datasets, start and watch runs, compare runs on a leaderboard, open any eval sample in Replay.
- **Simulator:** pick a world and scenario, drive it or let a model drive, batch evals.
- Keys: Space = estop; WASD/arrows = teleop; M = cycle mode (needs confirmation to enter autonomous); J/K/L and `,`/`.` = replay controls.

## 13. Project layout

```
ward_sim/
  SPEC.md
  protocol/            # shared schemas: messages, manifest, segment format, trajectory types
  agent/               # ward-agent for the Pi 5 (drivers/, safety/, modes/, logger/, api/)
  firmware/pico/       # Pico 2 firmware: motor PID, encoders (PIO), IMU, bump, watchdog (MicroPython or C)
  sim/
    server/            # FastAPI app: links/, recorder, sync, replay, driver runtime, jobs
    web/               # React UI
    worlds/            # MuJoCo scenes + scenarios
  learning/
    datasets/          # builder, loaders
    models/            # baselines
    train.py  eval.py  export.py
  drivers/             # planner + controller plugins (shared by sim offboard and agent onboard)
  tools/               # calibrate, validate-segment, convert, MCAP export
  library/  datasets/  runs/  calib/     # data (gitignored)
  samples/             # small sample segments
```

## 14. Milestones

1. **M1 – Foundation:** protocol package, segment writer/reader/validator, kinematic virtual Ward producing sample segments, Replay + Library UI. **Done (v0.1).**
2. **M2 – Live control:** WebSocket protocol, Live view, teleop, estop, modes, recording, all against the virtual Ward. **Done (v0.1), including the WebSocket link used for USB/Wi-Fi, tested against `ward-sim virtual-robot`.**
3. **M3 – Real Ward over USB:** ward-agent on the Pi: camera, head/ears/steering via PCA9685, Pico 2 firmware (motors, encoders, IMU, bump, watchdog), ToF, safety, on-robot logging, log sync. The existing face tracking is moved in as a behavior. Camera + head parts can start before the chassis is built.
4. **M4 – Data engine:** calibration tools, odometry fusion, curation UI, dataset builder.
5. **M5 – First planner:** baselines 1 and 2, training UI, open-loop evaluation and overlays.
6. **M6 – Driving:** pure pursuit, offboard driving, shadow mode, then autonomous mode on Ward; intervention logging.
7. **M7 – Closed-loop sim:** MuJoCo worlds, scenarios, batch closed-loop eval, sim data in training.
8. **M8 – Extras:** onboard inference on the Pi, Wi-Fi + BLE links, MCAP export, real-to-sim experiments.

Each milestone ends with passing tests and a demo you can run locally.


### 14.1 M3 plan: real Ward over USB (tracer bullet)

**Goal:** the sim talks to a `ward-agent` process exactly as it talks to the virtual Ward. The same program runs on the Pi with real drivers, or on the laptop with every device mocked, so the whole path (UI → link → agent → drivers → telemetry → on-robot logs → log sync) works before the hardware is wired.

**Shared core.** The command handling, modes and safety rules move out of the virtual Ward into `ward_agent.core.RobotCore`. The virtual Ward and the real agent both subclass it, so safety behaviour is identical by construction and covered by one set of tests. Subclasses only implement the body: apply motion, set head/ears/eyes, play sounds, configure sensors, read sensors.

**Drivers** (`agent/ward_agent/drivers/`), each with a mock behind the same interface, picked per device in `ward-agent.toml`:

| Device | Real driver | Mock |
|---|---|---|
| Camera Module 3 | `picamera2` (apt `python3-picamera2`), JPEG at the configured size/fps | Synthetic test card (moving pattern, timestamp, head angles drawn on it) |
| Head + ears (PCA9685 ch0–3) | `adafruit-circuitpython-servokit`; channels, neutral angles and limits from config (defaults from `jaqarx/Ward`: pan 90, tilt 130, ears ch2/ch3) | Records angles, slews at servo speed |
| Drive base (ELEGOO UNO + shield) | Serial line protocol to our UNO sketch (`firmware/uno/ward_base/`): motors, MPU6050, HC-SR04, line sensors, battery, **its own 300 ms motor watchdog** | Fake UNO speaking the same protocol over a pseudo-terminal, so the real serial driver code is exercised; kinematic model of the base |
| Eyes, speaker, mic, ToF, encoders | Not wired yet | Mocks (state only; encoders and ToF report `available: false`) |

**UNO serial protocol (v1)**, 115200 baud, ASCII lines ending in `*XX` (XOR checksum of the bytes before `*`, like NMEA):

| Direction | Line | Meaning |
|---|---|---|
| Pi → UNO | `M <left> <right>` | Motor PWM −255…255 per side. Any valid `M` feeds the watchdog |
| Pi → UNO | `S` | Stop motors now |
| Pi → UNO | `?` | Ask for `I` |
| UNO → Pi | `I ward-base <proto> <imu>` | Hello: firmware id, protocol version, IMU found (`mpu6050`/`none`) |
| UNO → Pi | `T <ms> <ax> <ay> <az> <gx> <gy> <gz> <encL> <encR> <us_mm> <line> <batt_mv> <flags>` | Telemetry at 50 Hz: accel in mg, gyro in 0.01 °/s, encoder ticks (0 until fitted), ultrasonic mm (0 = no echo), line sensor bits, battery mV, flags (bit0 watchdog tripped, bit1 stopped by `S`) |

The Pi converts Twist (linear, angular) into left/right PWM with a calibrated gain (`base.pwm_per_mps`, `base.track_m`, `base.min_pwm` dead-band in config). Without encoders this is open loop; when encoders are fitted the same protocol carries ticks and a wheel-speed PID can move onto the UNO.

**Safety layers** (outermost first): browser heartbeat → agent (500 ms, shared core) → UNO watchdog (300 ms without `M`) → physical power switch. The agent also stops on serial loss and refuses motion if the base never said hello.

**On-robot logging.** `record` starts and stops a SessionRecorder on the Pi into `~/ward/library` (same segment format, `recorded_by: "ward-agent"`, `log_source: "ward-agent"`). A storage cap (default 15 GB, `logging.max_gb`) deletes the oldest segments already fetched by the sim, then refuses to record if still over. The agent serves `GET /v1/segments`, `GET /v1/segments/{id}` and `GET /v1/segments/{id}/archive` (tar). The sim's Library gets **Fetch from robot**: it lists the robot's segments, downloads the ones it doesn't have, validates checksums, and marks them fetched on the robot (`POST /v1/segments/{id}/fetched`).

**Behaviours.** The face tracking from `jaqarx/Ward` (Haar cascade, P-controller KP 0.015, ears happy/sad) becomes a behaviour toggled by a new `behavior` command; it only moves the head in `idle`/`manual` (the head is locked forward otherwise). Needs OpenCV (apt `python3-opencv`); rejected cleanly if missing.

**Running it.**
- Laptop, all mocked: `uv run ward-agent serve --mock` then connect the sim with **USB** or **Wi-Fi** to `http://127.0.0.1:8766` (8765 is taken on this laptop).
- Pi: `agent/README.md` covers the venv (`--system-site-packages` for picamera2), I2C, the UNO sketch upload, USB networking (Pi 5 USB-C in gadget mode, Pi at `10.55.0.1`), and a systemd unit.

**Slices** (each one ends runnable and tested):
1. Shared core extracted; virtual Ward on it; all existing tests still pass.
2. `ward-agent serve --mock`: camera, head/ears, base mocks; sim connects over the WebSocket link and drives it.
3. UNO protocol + serial driver + fake UNO over a pty + the UNO sketch.
4. On-robot recording, storage cap, segment API, Fetch from robot.
5. Real Pi drivers (picamera2, servokit) + Pi setup guide. *Needs hardware to verify.*
6. Face-tracking behaviour.

## 15. Decisions so far

| # | Decision |
|---|---|
| Segments | One folder per segment with its own assets; JSON metadata, PCD for point clouds |
| Protocol | Our own, ROS-style, over FastAPI REST + WebSocket; USB Ethernet gadget as the main link |
| LiDAR | Camera-first; lidar supported in the format and simulator, no hardware yet |
| Chassis | Custom 3D-printed Ackermann; parts list in section 2.1 |
| Odometry | IMU (BNO085) + motor encoders, via a Pico 2 |
| Camera | Head locked forward while driving |
| First task | Roam indoors without crashing |
| Training | Local NVIDIA RTX PRO 5000 |

## 16. Open questions

- **Q1 Parts list:** happy with section 2.1? In particular, the Pico 2 as a low-level controller (adds a small firmware piece to the project) and the ToF sensor + bump switch (cheap, but they make collision labels and safety much better).
- **Q2 Planner location:** start on the laptop (recommended: fast iteration, uses the GPU, full logging), move onto the Pi later?
- **Q3 On-robot storage:** how much disk can Ward use for logs (32 GB SD card today)? At 15 fps JPEG, recording is roughly 1–2 GB per hour. A USB SSD or bigger SD card is worth considering.
- **Q4 Start order:** begin M1–M2 (format, replay, live UI against the virtual Ward) now, while the chassis is designed and printed?
