# Blocksworld demo with a myCobot 280

A BDI agent written with [JaKtA](https://github.com/jakta-bdi/jakta) plays blocksworld with real cubes. Its
body is a **myCobot 280 (M5)** arm sitting on the table edge, with a 3D-printed ring around it:

* **9 bays** (`bay1`…`bay9`) where cubes wait,
* **3 tower bases** (`T1` `T2` `T3`) where towers up to 4 cubes are built,
* a **colour station**: an M5Stack Unit Color (TCS3472) facing up, over which the robot holds a cube to read it.

There is no camera: the agent knows the world from what it did and what it read.

![ring seen from the audience](hardware/ring-v3/render_audience_view.png)

## Pieces

| folder | what | state |
|---|---|---|
| `firmware/` | robot firmware (PlatformIO, C++): a W3C WoT Thing with actions `goTo`, `grab`, `release`, `readColor`, `setLed`, `stop`, a status screen and an on-robot setup menu | written, host-tested, **not yet on the robot** |
| `clients/` | Kotlin and Python clients of the robot API | written |
| `agent/` | the JaKtA agent | to do |
| `twin/` | digital twin: firmware code on the PC + official URDF in a 3D web view | designed, assets included |
| `hardware/` | printable ring (STLs), its generator, reach analysis | designed, not yet printed |
| `docs/` | architecture, API contract, hardware facts, decisions, bring-up checklist, roadmap | |

Start with `docs/architecture.md`. Coding agents: read `AGENTS.md`.

## Quick start (once the ring is printed)

1. Print and assemble the ring: `hardware/ring-v3/PRINTING.md`.
2. Flash the firmware: `firmware/README.md`.
3. On the robot: hold B → setup → teach one position, test, teach colours.
4. `python3 clients/python/cobot.py http://mycobot.local demo`
