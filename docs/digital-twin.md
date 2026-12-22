# Digital twin (to build in `twin/`)

Goal: test the whole system — agent, robot API, firmware logic, screen — on a laptop, with a 3D view of
the robot, the ring and the cubes, before (and alongside) the real robot.

## Approach: firmware in the loop

Do **not** re-implement the robot API in another language: it would drift from the firmware. Instead
run the **real firmware sources** on the PC, as `firmware/tools/hostsim` already does, and replace only
the hardware underneath:

```
 agent (JaKtA) ──HTTP──▶ twin server (C++17, PC)                         browser (three.js)
                         ┌──────────────────────────────────────────┐   ┌──────────────────────────┐
                         │ firmware sources, unchanged:             │   │ URDF robot (official     │
                         │  Thing, Actions, Skills, Workspace,      │   │ meshes), ring STLs,      │
                         │  Setup, Display, ColorSensor, State      │   │ cubes, M5 screen panel,  │
                         │ ───────────── host stubs ──────────────  │   │ buttons A/B/C,           │
                         │ HTTP: real server (e.g. cpp-httplib)     │   │ scenario editor          │
                         │       in place of ESPAsyncWebServer stub │◀─▶│                          │
                         │ Serial2: virtual Atom ───────────────────┼WS─▶ joint angles, gripper,  │
                         │   (IK on the URDF chain, timed motion,   │   │ cube poses, screen frames│
                         │    gripper, error codes)                 │   └──────────────────────────┘
                         │ I2C colour sensor: reads the twin world  │
                         │ M5 display: draw-call log → browser      │
                         │ buttons: from the browser                │
                         └──────────────────────────────────────────┘
```

The agent talks to `http://localhost:<port>` exactly as it would to `http://mycobot.local`: same Thing
Description, same completion and `409 busy` behaviour, same errors, because it is the same code.

## What exists already

* `firmware/tools/hostsim/`: all firmware sources (except `main.cpp`) build on the PC with stubs; a fake
  Atom on the serial link parses Elephant frames, moves instantly, simulates cubes and the gripper.
  `sim.cpp` drives the real action code end-to-end.
* The display stub logs every draw call (`gfxLog`); `firmware/tools/hostsim/screens/` turns these logs
  into images (`render.sh` → `firmware/docs/screens.png`; fonts mapped by index, see the stub's
  `GFX::setFont`). The browser can draw the same list on a 320×240 canvas.
* `hardware/analysis/kin.py` / `ikfull.py`: forward kinematics from Elephant's URDF chain and a numerical
  IK with the gripper pointing down (Python, as a reference for a C++ port).
* `twin/assets/mycobot_280_m5/`: Elephant's official URDF of the 280 M5 with the adaptive gripper and its
  meshes (BSD-3, see `SOURCE.md`).
* `hardware/ring-v3/*.stl` and `positions.json`: the ring and the cubes.

## Pieces to build

1. **Twin server** (`twin/server/`, C++17, CMake): links the firmware sources with the host stubs, a
   real HTTP server implementing the subset of the ESPAsyncWebServer API the firmware uses (including
   `pause()` + later `send()` for held requests, query params, headers, SSE), and a WebSocket to the
   browser. A `main` replaces the Arduino `setup()/loop()` with a loop at the same rhythm.
2. **Virtual Atom**: same frame protocol as the real one. `SEND_COORDS` → IK (gripper pointing down,
   joint limits from the URDF) → joint trajectory over time (speed-dependent; linear vs joint
   interpolation as in mode 1 / 0); `IS_IN_POSITION`, `IS_MOVING`, `GET_COORDS`, `GET_ANGLES`; error
   codes for unreachable targets (32) and joint limits; `STOP`; gripper value moving over ~0.5 s,
   stopping at the cube's width when a cube is between the fingers.
3. **World model**: cubes with colours in pockets/towers (scenario file); a cube between closed fingers
   is attached to the gripper; on release it drops onto what is below (pocket floor, cube top, or table
   — flag it as an error if it lands off-pocket). Colour sensor stub returns the colour of the cube held
   over the station (plus noise), or the empty station.
4. **Browser view** (`twin/web/`, three.js + `urdf-loader` from gkjohnson/urdf-loaders, which loads
   Collada meshes): robot from the URDF, ring STLs, cubes, the M5 screen as a canvas, buttons A/B/C,
   play/pause, speed factor, a scenario editor (which colour in which bay), and a log of API calls.
5. **Calibration in the twin**: place the ring in the virtual world with a known rotation (e.g. 185° as
   on the real robot, which is turned around) so the teach-one procedure is exercised for real.

## Fidelity notes

* Frames: the firmware works in Atom `get_coords` coordinates. The twin's Atom must report the same
  frame (joint-1 frame origin, flange or tool point as the real Atom does — check against the real robot
  during bring-up and adjust).
* Joint limits: the URDF says J1 ±168°, J2 ±140°, J3 ±150°, J4 ±150°, J5 −155…160°, J6 ±180° (radians in
  the file, where joint names are shifted by one: `joint2_to_joint1` is J1); the reach analysis used these
  minus 8°.
* Euler convention for coords: Elephant's R = Rz·Ry·Rx (see `hardware.md`).
* Timing: unknown on the real robot until measured; make speeds configurable and calibrate the twin's
  speed model against the bring-up measurements.

## Shadow mode (optional, later)

To show the real robot's motion in the same 3D view, the firmware would need to expose its joint angles
(e.g. a read-only `pose` property or an SSE stream). It does not today (removed to keep the API at the
domain level). Ask the project owner before adding it.
