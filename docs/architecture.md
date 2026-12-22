# Architecture

## The demo

An agent plays blocksworld with 30 mm cubes on a printed ring around a myCobot 280. People watch from
across the table; the robot's screen tells them what it is doing ("GRABBING / BAY 3"). There is no
camera: the agent knows the world from its own actions and from reading colours.

```
        ┌──────────────────────── laptop ─────────────────────────┐
        │  JaKtA agent (Kotlin)                                    │
        │   beliefs: where each cube is, colours, tower heights    │
        │   goals / plans: blocksworld                             │
        │   skills: goTo, grab, release, readColor, setLed, stop   │
        │        │  CobotThing client (HTTP, one call = one skill) │
        └────────┼─────────────────────────────────────────────────┘
                 │ Wi-Fi, W3C WoT Thing (HTTP + JSON, SSE events)
        ┌────────▼──────── M5Stack Basic (ESP32) in the robot's base ──────────────┐
        │  firmware/: Thing server, motion sequences, calibration, colour matching,│
        │  status screen, setup menu (buttons A B C)                                │
        │        │ Serial2 1 Mbaud (Elephant's frame protocol)    │ I2C (Grove A)   │
        └────────┼────────────────────────────────────────────────┼────────────────┘
        ┌────────▼────────┐                                 ┌──────▼──────────────┐
        │ Atom (robot head)│ kinematics, servos,            │ M5Stack Unit Color │
        │ AtomMain firmware│ adaptive gripper, RGB LED       │ TCS3472, face up   │
        └──────────────────┘                                 └────────────────────┘
```

## Who knows what

| concern | owner | why |
|---|---|---|
| where places are (bays, towers, station, home) in robot coordinates | firmware | geometry of the printed ring; taught once on the robot |
| safe paths, grab/release motions, gripper orientation per pocket | firmware | needs the arm's coordinates and limits |
| matching a sensor reading to a taught colour name | firmware | sensor-specific; names taught on the robot |
| where the robot is, whether its hand holds a cube | firmware | its own body state |
| what the robot is doing now (for the audience) | firmware | shown on its screen from its own state |
| which cube is where, tower heights, colour ↔ position | **agent** | world model = beliefs |
| what to do, in which order, recovering from failures | **agent** | goals and plans |
| which level to place on | **agent** | follows from its beliefs |

Decisions behind this split are in `decisions.md`. In short: the firmware is a **blocksworld-specific
body** (flashed for the demo), so it may know the ring and show domain-level actions on its screen,
but it holds no world state, no queue and no search logic.

## Interaction pattern

The agent calls one skill at a time and waits for its answer (the HTTP request returns when the motion
is done). A failure answer is information: "nothing to grab at bay3" means the agent's belief about
bay3 was wrong, so it should update beliefs and re-plan.

A typical move:

```
goTo(bay3) → grab → goTo(station) → readColor → goTo(T1, level=k) → release
```

where `k` = number of cubes the agent believes are on T1.

## Calibration

The ring is printed, so all places are known in the ring's frame (`firmware/include/config.h`,
`hardware/ring-v3/positions.json`). The ring is centred on the robot's axis, so **one taught place**
fixes the ring's rotation, the table height and the gripper's orientation; more taught places refine
the fit (least-squares rotation + offset). Teaching is done on the robot (setup menu): rest the open
gripper on the plate around a pocket and save. Every pocket is turned to face the robot axis, so the
gripper turns with each pocket's polar angle.

## Timing

Not measured yet. Expect several seconds per `goTo` and per `grab`/`release` at normal speed; plan the
demo pacing after the bring-up.
