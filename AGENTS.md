# AGENTS.md — instructions for coding agents

You are working on the **blocksworld demo**: a BDI agent (written with JaKtA, Kotlin) plays blocksworld with
real cubes, using a myCobot 280 robot arm as its body. This repository is a monorepo: robot firmware,
agent-side code, clients, 3D-printed hardware and documentation.

Read this file first, then `docs/architecture.md` and `docs/robot-api.md`. The other docs are reference.

## Current state (read before changing anything)

| part | state |
|---|---|
| `hardware/ring-v3/` | 3D-printable ring, final design, **not yet printed/tested** |
| `firmware/` | complete PlatformIO project. **Never compiled for the ESP32, never run on the robot.** Host-side tests and a simulated arm pass (`firmware/tools/hostsim/run.sh`). |
| `clients/kotlin/CobotThing.kt` | thin HTTP client for the robot API, not compiled yet |
| `clients/python/cobot.py` | same in Python (stdlib only), syntax-checked |
| `twin/` | digital twin, **to build** (design in `docs/digital-twin.md`); official URDF + meshes already in `twin/assets/` |
| `agent/` | **does not exist yet: your main job** (see `docs/roadmap.md`) |

Things nobody has confirmed on real hardware are listed in `docs/bring-up-checklist.md`. Do not state
in code comments or docs that something "works" on the robot until it has been checked there.

## Target layout

```
blocksworld-demo/
├── AGENTS.md, CLAUDE.md, README.md
├── docs/                 architecture, robot API contract, hardware, decisions, roadmap, checklist
├── firmware/             PlatformIO project for the M5Stack Basic in the robot's base (C++17, Arduino)
├── clients/
│   ├── kotlin/           robot client (to become a Gradle module, see roadmap)
│   └── python/           debugging client / scripts
├── agent/                (to create) JaKtA agent, Gradle (Kotlin DSL)
├── twin/                 (to create) digital twin: firmware sources on the PC + virtual Atom + 3D web view
└── hardware/
    ├── ring-v3/          STLs, positions.json, print notes, renders
    ├── generator/        parametric source of the ring (Python: manifold3d, trimesh, shapely)
    └── analysis/         reach/kinematics scripts used to design the layout (numpy, scipy, shapely)
```

## The one rule of the architecture

**The robot is the agent's body, not its mind.** Keep the responsibilities where `docs/architecture.md`
puts them:

* The firmware knows geometry (where the places are), safe motion, grabbing, releasing, reading a
  colour, and its own state (where it is, whether it holds a cube). It shows on its screen what it is
  doing.
* The firmware does **not** know which cube is where, does not plan, does not search for colours, does
  not queue actions, does not decide tower levels.
* The agent owns the world model (beliefs), goals and plans, and the colour ↔ position memory.

If a feature request seems to need the firmware to know about the world, it belongs in the agent.
Ask the project owner before moving a responsibility across this line.

## The robot API is a contract

`docs/robot-api.md` is the contract between firmware and agent. Whenever you change one side:

1. update `docs/robot-api.md` first,
2. change the firmware (`firmware/src/Skills.cpp` for actions, `firmware/src/Thing.cpp` for the Thing
   Description and properties),
3. change both clients (the twin runs the firmware sources, so it follows automatically),
4. run the firmware host tests.

Key semantics you must preserve (they were explicit requirements):

* a motion action's HTTP request is **answered when the motion has finished** (that is how the agent
  chains skills);
* **no queue**: a motion request while another runs is refused with `409 busy`;
* `grab` / `release` / `readColor` act where the last `goTo` left the robot;
* `goTo` always stops *above* the place;
* `stop`, `setLed` and property reads answer immediately, even during a motion.

## Firmware

* Build: `cd firmware && cp include/secrets.h.example include/secrets.h && pio run`.
  Platform is pioarduino (ESP32 Arduino core 3.x); libraries: M5Unified, ArduinoJson 7,
  ESP32Async AsyncTCP + ESPAsyncWebServer 3.x (request continuation `request->pause()` is used).
* Host tests (no robot, no ESP32 toolchain): `cd firmware && ./tools/hostsim/run.sh`
  (needs g++ and ArduinoJson: after one `pio run`, or `ARDUINOJSON=/path/to/ArduinoJson/src`).
  `test` checks calibration maths, input validation, the Thing Description; `sim` runs the real action
  code against a simulated arm on the serial link. Keep both passing; extend `sim.cpp` when you change
  behaviour.
* The stubs in `tools/hostsim/stubs/` imitate only what the firmware uses. When you use a new library
  call, add it to the stub, and check the real signature in the library's source.
* `include/secrets.h` holds Wi-Fi credentials and is git-ignored. Never commit it.
* Screen texts are English and live in `src/Display.cpp` and `src/Setup.cpp`; keep them short (the
  screen is 320×240 and read from a distance).
* Geometry constants are in `include/config.h`. Heights there are **fingertip heights above the table**.

## Agent side

* Language: Kotlin (JVM), build with Gradle Kotlin DSL. Framework: JaKtA
  (<https://github.com/jakta-bdi/jakta>, docs <https://jakta-bdi.github.io>, Maven group
  `it.unibo.jakta`). **Check the current JaKtA API in its docs/sources before writing agent code; do
  not guess DSL names.** The project owner works with JaKtA and can answer questions about it.
* JaKtA has an explicit notion of skill for low-level controls: wrap each robot action as one skill
  (see `docs/agent-design.md`).
* Every robot call can fail with a reason; the agent must treat failures as normal outcomes
  (re-plan, re-read the world), not exceptions to crash on.

## Digital twin

`docs/digital-twin.md`. The rule: the twin runs the **firmware's own sources** on the PC (as
`firmware/tools/hostsim` does) over a virtual Atom; never re-implement the robot API separately. Keep the
firmware sources portable enough for that (hardware access only through the stubbed APIs).

## Hardware files

* `hardware/ring-v3/*.stl` are generated by `hardware/generator/cube_bank_v2.py` from the robot's
  original yellow plate (`base_yellow_plate.3mf`). Do not edit STLs by hand: change the generator and
  regenerate. If you change pocket positions, update `positions.json`, `firmware/include/config.h`
  (`LOCATIONS`) and `docs/hardware.md` together.

## Conventions

* Commit messages: imperative, one topic per commit; mention the part (`firmware:`, `agent:`, `docs:`,
  `hardware:`).
* Keep docs in English. Talk to the project owner in the language they use.
* Prefer small, verifiable steps; when something can only be checked on the robot, say so and add it
  to `docs/bring-up-checklist.md`.
