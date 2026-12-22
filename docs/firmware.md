# Firmware internals

User-level documentation (API, screen, setup menu, build) is `firmware/README.md`. This page is for
changing the code.

## Tasks

* **motion task** (core 1, `Actions.cpp`): runs the one accepted motion action (`Skills.cpp`), updates
  `robotState`, marks the robot free, then finishes the job.
* **async TCP task** (ESPAsyncWebServer): parses requests, validates input, submits actions. A motion
  request is *paused* (`request->pause()`) and stored as a waiter.
* **loop()** (`main.cpp`): buttons and setup menu, answers paused requests whose job finished
  (`actions::serviceWaiters`), polls the arm's pose when idle, LED status, screen at ≤5 Hz (redrawn only
  on change).

Shared state is `robotState` (guarded by a recursive mutex, `StateLock`); jobs are guarded by
`jobsMutex`. Never take `jobsMutex` while holding `StateLock`'s owner work that waits on it (see the
comments in `Actions.cpp`).

## Modules

| file | role |
|---|---|
| `CobotLink` | Elephant frame protocol on Serial2: send, wait for the reply frame of the same command, retries |
| `Workspace` | ring ↔ robot transform (1 reference: rotation + z; ≥2: least-squares rigid fit), grasp/hover/transit poses, gripper yaw per pocket (R = Rz(Δ)·R_ref, Elephant ZYX Euler) |
| `Skills` | the actions; `travelTo`: up to travel height → radial to the travel ring → joint move around it → linear to hover |
| `ColorSensor` | TCS34725 via `M5.Ex_I2C`; samples per colour; nearest-sample matching with tolerance |
| `Setup` | on-screen menu state machine |
| `Display` | builds a `Frame` from the state, draws it only when its signature changes |
| `Thing` | routes, Thing Description, property readers |
| `State` | robot state and persisted settings (`Preferences`) |

Persisted in flash (Preferences namespaces): `bw-cal` (calibration), `bw-colors` (colour samples),
`bw-set` (settings).

## Host tests

`tools/hostsim/run.sh` compiles all sources except `main.cpp` with stand-in headers
(`tools/hostsim/stubs/`) and runs:

* `test.cpp` — calibration (known transform → all places, gripper yaw), input validation, Thing
  Description (written to `/tmp/td.json`), property readers;
* `sim.cpp` — a fake Atom on the serial link (frame parser, instant moves, cubes in pockets, gripper
  closes on a cube or on nothing) driving the real action code: chaining, failures, busy refusal, stop,
  setup lock.

The stubs only imitate what the code uses; they cannot catch ESP32-specific compile errors.
