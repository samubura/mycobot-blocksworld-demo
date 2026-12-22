# myCobot 280 blocksworld firmware

Firmware for the **M5Stack Basic in the base of the myCobot 280 (M5 version)**, loaded for the blocksworld demo. It makes the robot a **W3C Web of Things Thing** that speaks the demo's language: *go to bay 3*, *grab*, *go to T1 level 2*, *release*, *read the colour*.

It replaces Elephant's *Transponder* firmware on the Basic. The Atom in the robot's head keeps its own firmware and does the kinematics. **To use the robot normally again (myStudio, pymycobot), flash Transponder with myStudio.**

Part of the blocksworld monorepo: the API contract is `../docs/robot-api.md`, the clients are in `../clients/`.

> **Status: not compiled for the ESP32 and not run on the robot yet.** The sources build and run on a PC with stand-in headers: calibration maths, Thing Description and input checks are tested, and the real action and motion code ran against a simulated arm (`tools/hostsim/run.sh`). The first `pio run` may still show compile errors, and the first moves need care (see *First run*).

## Who does what

| the robot (this firmware) | the agent |
|---|---|
| where the bays, towers and colour station are (taught once) | which cube is where |
| how to get somewhere safely, grab, release, read a colour | what to do and in which order |
| where **it** is, whether its hand holds a cube | goals, plans, memory of colours |
| shows on its screen what it is doing | |

The robot keeps no model of the world and **no queue**: one motion at a time.

## The API

Places: `bay1` … `bay9`, `T1` `T2` `T3`, `station` (colour sensor), `home` (parking). Levels: towers 0–3 (0 = on the base, 1 = on one cube, …); everything else only 0.

| action | input | does |
|---|---|---|
| `goTo` | `location`, `level` | travels safely and stops **above** that spot. The hand stays as it is. |
| `grab` | – | where the robot is: open, go down, close, come back up. Fails if the hand closed on nothing. |
| `release` | – | where the robot is: go down, open, come back up. Fails if the hand is empty. |
| `readColor` | – | at the station: lower the held cube over the sensor, read, come back up. |
| `setLed` | `r`,`g`,`b`, or `mode:"status"` | head LED; `status` hands it back to the state colours |
| `stop` | – | stops the arm now |

`grab`, `release` and `readColor` act where the last `goTo` left the robot. If it is not above a place (never moved, stopped halfway, a move failed) they fail with *"not above any location: goTo one first"* and nothing moves.

Moving a cube is four calls:

```
POST /actions/goTo     {"location":"bay3"}
POST /actions/grab
POST /actions/goTo     {"location":"T1","level":2}
POST /actions/release
```

`readColor` answers `{"color":"red","nearest":"red","distance":0.021,"tolerance":0.06,"certainty":0.18,"rgb":[…]}`. `color` is `null` when the reading is not within the tolerance of any taught colour; `nearest` still says which one came closest.

Properties (read-only, `GET /properties/<name>`): `status` (state, running action, `at` = where the robot is, `holding`), `lastColor`, `colors` (taught colour names), `led`.

Thing Description: `http://<ip>/.well-known/wot` or `http://mycobot.local/td`.

### Completion, chaining, busy

**A motion request is answered when the motion has finished.** The firmware keeps the HTTP request open and answers it from its main loop when the action ends, so chaining is calling one action after the other.

| answer | meaning |
|---|---|
| `200` `{"status":"completed","output":{…}}` | done |
| `500` `{"status":"failed","error":"nothing to grab at bay2"}` | the robot could not do it; the reason is in `error` |
| `409` `busy: goTo (action 13) is still running` | another motion is running: **refused, not queued** |
| `409` `in setup: …` | someone is using the setup menu on the robot |
| `409` `{"status":"cancelled"}` | the action was stopped (button A, `stop`, `DELETE`) |
| `400` | bad input (unknown place, level too high) |
| `202` + `Location` | still running after 3 minutes; poll the `Location` |

The robot is freed *before* the answer goes out, so a client that sends the next action as soon as it has the answer is accepted. `stop`, `setLed` and property reads are always answered at once, even while a motion runs.

Without holding a connection: `POST /actions/goTo?async=true` answers `201` + `Location: /actions/17` at once; `GET /actions/17?wait=30` waits for it; `DELETE /actions/17` stops it. `GET /events` streams every status change (server-sent events).

## The screen and buttons

![screens](docs/screens.png)

A coloured bar with the state (READY, BUSY, ERROR, SETUP, OFFLINE), then in big letters what the robot does and where: *GRABBING / BAY 3*, *GOING TO / T2 / level 2*. After `readColor` the colour shows as a large patch for 20 s (UNKNOWN if out of tolerance). Errors show a short phrase in big letters and the API's message small. The words are in `src/Display.cpp` (`verbFor`, `errorFor`) and `src/Setup.cpp`. The screen is redrawn only when something changes.

Over each button the screen says what it does now:

* **A**: STOP, always (in the menu: previous).
* **B held 1.5 s**: setup menu (only when no motion is running).
* **C**: info page (address, calibration, colours taught).

## Setup menu (on the robot, no laptop)

A / C scroll, B confirms, holding B goes back. While the menu is open, motions from the network are refused (`409`), so nobody moves the arm while you hold it.

| item | what it does |
|---|---|
| **TEACH POSITION** | choose a bay or tower, OK: the gripper opens and the arm goes limp (**hold it!**). Rest the open gripper on the plate around that pocket, vertical, fingers square to the pocket's sides (a cube in the pocket helps centring), then SAVE. **One taught place calibrates all of them.** A second one far from the first also corrects small offsets and shows the fit error. |
| **TEST POSITION** | goes above a place; DOWN goes to grab height (fingertips 2 mm above the plate) so you can check by eye; UP comes back. |
| **TEACH COLOUR** | choose the name, put that cube on the station, READ. Turn the cube and READ again 2–3 times: each reading is a sample, and the spread of the samples widens that colour's tolerance. DONE when finished. |
| **GRIPPER TEST** | CLOSE / OPEN, and shows the gripper's reported position. Close on nothing and on a cube: the two numbers must differ clearly (see *Empty grab*). |
| **SPEED** | SLOW / NORMAL / FAST |
| **GRIPPER TURN** | the pockets all face the robot, so the gripper turns with each one (FOLLOWS THE BAY). If it turns the wrong way choose REVERSED; FIXED never turns it. |
| **CLEAR POSITIONS / COLOURS** | |
| **EXIT** | |

Everything is kept in flash.

## Colour matching

A reading is normalised (r/c, g/c, b/c, so brightness matters little) and compared with every sample of every taught colour; the distance also has a small brightness term so white, grey and black separate. The closest colour is accepted only if the distance is within its **tolerance**: at least `COLOR_TOLERANCE_MIN` (0.06), or 1.5 × the spread of its own samples if that is wider. Otherwise `color` is `null`. These numbers are first guesses (`include/config.h`): after teaching, read each cube a few times and look at `distance` and `certainty` in the answers to tune them.

## Empty grab

The gripper has no "empty" signal of its own. After closing, the firmware reads the gripper's **reported position** (0 closed … 100 open): on a 30 mm cube it should stop around the cube's width, on nothing it closes almost fully. Below `gripperEmptyBelow` (8) counts as empty. This only works if your gripper reports its real position rather than the commanded one: check with **GRIPPER TEST** before relying on it. If both numbers come out the same, the grab cannot detect an empty hand.

## Build and flash

```sh
cp include/secrets.h.example include/secrets.h      # put your Wi-Fi name and password in it
pio run -t upload                                   # USB cable to the M5 Basic in the base
pio device monitor                                  # prints the IP address
```

Gripper in the Atom (head), Unit Color in **Grove port A** (red, on your left facing the screen), 2.4 GHz Wi-Fi.

## First run (a hand near button A)

1. The bar should go from OFFLINE to READY when the arm answers.
2. Setup → SPEED → SLOW.
3. Setup → GRIPPER TEST: close on nothing, then on a cube.
4. Setup → TEACH POSITION on **BAY 5**.
5. Setup → TEST POSITION on a few bays and towers: the gripper should stop 45 mm above each, fingers square to the pocket. DOWN on one to check the height. If the fingers turn the wrong way from bay to bay, GRIPPER TURN → REVERSED.
6. Setup → TEACH COLOUR, 2–3 samples per colour.
7. EXIT, then `python3 ../clients/python/cobot.py http://mycobot.local demo`.

## How a move is done

Every `goTo` goes the same way, so the arm never sweeps through the cubes: straight **up** to travel height (fingertips 160 mm: a held cube clears a 4-cube tower), out or in to the **travel ring** (185 mm from the axis), **around** it (mostly the base turns), then to the point 45 mm **above** the target. `grab` and `release` go down and up slowly. Each move waits until the arm reports it is there (or has stopped within 3 mm), reads the Atom's error code if it stalls, and gives up after 20 s. The fingertips are never sent lower than 1 mm above the plate.

## Files

| file | what |
|---|---|
| `include/config.h` | pins, geometry, the places (ring frame, mm), speeds, colour names and matching |
| `src/Skills.cpp` | the actions: goTo, grab, release, readColor, setLed, stop |
| `src/Actions.*` | one-motion-at-a-time runner, answering held requests, events |
| `src/Thing.*` | HTTP routes and the Thing Description |
| `src/Workspace.*` | calibration: ring frame ↔ robot frame, grasp / hover / travel poses |
| `src/Setup.*` | the setup menu |
| `src/Display.*` | the screen |
| `src/CobotLink.*` | the Atom's serial protocol (same frames as pymycobot) |
| `src/ColorSensor.*` | TCS34725 on Grove A, colour samples and matching |
| `src/State.*` | the robot's own state and settings |
| `tools/hostsim/run.sh` | builds the sources on a PC, runs the tests and the simulated arm |
