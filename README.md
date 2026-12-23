# Ward Sim

A local toolkit for developing **Ward**, a Raspberry Pi 5 robot, and for learning how an autonomous robot works end to end: drive it, log everything, replay it, and (in later milestones) train a planner on the logs. The design is in [SPEC.md](SPEC.md).

What works today (milestones M1–M2):

- **Live:** connect to a robot, drive it with WASD/arrows, change modes, send any command it advertises (forms are generated from the robot's manifest), e-stop (Space), and record.
- **Virtual Ward:** a simulated robot in a generated room, with a ray-cast camera, ultrasonic sensor, IMU, wheel odometry and an optional 16-ring dual-return 3D lidar. It enforces the same safety rules the real robot must: 500 ms heartbeat watchdog, latching e-stop, and teleop during autonomous mode counts as an intervention.
- **Log segments:** ~30 s folders with `segment.json`, `events.jsonl` and `assets/` (JPEG frames, PCD point clouds, IMU/odometry/control streams, logs, config, metrics, checksums). See SPEC.md section 8.
- **Library and Replay:** browse sessions, validate, tag and rate segments, and replay camera, bird's-eye view (odometry, lidar, ultrasonic), state and events on one timeline.
- **Links:** in-process virtual robot, plus a WebSocket link for USB and Wi-Fi (the same ward-agent API). Bluetooth is not built yet.

## Run it

Needs Python 3.12+ and [uv](https://docs.astral.sh/uv/). Node.js comes from a Python wheel inside the project, so nothing is installed system-wide.

```bash
uv sync                          # Python deps + project-local Node.js
./scripts/build-web.sh           # build the UI once (and after UI changes)
uv run ward-sim serve            # http://127.0.0.1:8000
```

Then open http://127.0.0.1:8000 and choose **Virtual Ward → Connect**, switch the mode to **manual**, and drive with WASD.

Other commands:

```bash
uv run ward-sim gen-samples --duration 60 --lidar   # write a sample session into ./library
uv run ward-sim validate library                    # check every segment (structure, refs, checksums)
uv run ward-sim virtual-robot --port 8765           # virtual Ward behind the real robot API;
                                                    # connect via Wi-Fi to http://127.0.0.1:8765
./scripts/dev-web.sh                                # hot-reload UI on :5173 (with `serve` running)
```

## Tests

```bash
uv run pytest                                        # format, virtual robot, server, network link
source scripts/node-env.sh && (cd sim/web && npm test)   # frontend helpers
```

## Layout

```
protocol/ward_protocol/   shared: segment format, writer/reader/validator, PCD, messages, manifest, commands
sim/server/ward_sim/      server: app.py (API), session.py (live), links.py, recording.py, samples.py,
                          robot_server.py (robot API), virtual/ (world, sensors, robot, runner)
sim/web/                  React + TypeScript UI
tests/                    pytest suite
library/                  recorded segments (gitignored)
```

## Safety notes

- The server binds to `127.0.0.1` by default. Anyone who can reach the port can drive the robot.
- Heartbeats come from the browser tab. Closing or freezing the tab stops the robot within 500 ms. The real ward-agent must enforce this on the Pi too (SPEC.md section 10.4).
