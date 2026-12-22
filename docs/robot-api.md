# Robot API (contract between firmware and agent)

The robot is a W3C Web of Things Thing over HTTP on the local Wi-Fi. No authentication (`nosec`): the
demo runs on a trusted local network.

* Thing Description: `GET http://<ip>/.well-known/wot` (also `/td`), content type `application/td+json`.
* mDNS: `http://mycobot.local/` (hostname set in `firmware/include/secrets.h`), DNS-SD service `_wot._tcp`.
* All bodies are JSON. CORS is open (`*`).

Implementation: actions in `firmware/src/Skills.cpp`, routes and Thing Description in
`firmware/src/Thing.cpp`, completion and busy logic in `firmware/src/Actions.cpp`.

## Places and levels

| place | what | levels |
|---|---|---|
| `bay1` … `bay9` | pockets where cubes wait | 0 |
| `T1`, `T2`, `T3` | tower bases | 0 (on the base) … 3 (on three cubes): max 4 cubes |
| `station` | colour sensor | 0 |
| `home` | parking point on the travel ring, toward the audience | 0 |

Names are case-insensitive. Seen from the audience (across the ring from the robot): towers on the
left, bays on the right, station in the middle. See `hardware.md` for coordinates.

## Actions — `POST /actions/<name>`

| action | input | output (`output` field) | kind |
|---|---|---|---|
| `goTo` | `{"location": "<place>", "level": 0}` (level optional, default 0) | `{"location","level"}` | motion |
| `grab` | none | `{"location","level","gripper"}` | motion |
| `release` | none | `{"location","level"}` | motion |
| `readColor` | none | `{"color","nearest","distance","tolerance","certainty","rgb"}` | motion |
| `setLed` | `{"r","g","b"}` 0–255, or `{"mode":"status"}` | `{"mode"}` | instant |
| `stop` | none | `{"stopped":true}` | instant |

Semantics:

* **`goTo`** travels along a fixed safe path and stops **above** the place: 45 mm above the grab height
  for that level. The hand stays as it is (open, closed, holding).
* **`grab`** acts where the last `goTo` left the robot: open, go down, close, come back up to the same
  point. **Fails** with `nothing to grab at <place>` if the gripper closed on nothing (see
  `bring-up-checklist.md`: this depends on the gripper reporting its real position). Fails if already
  holding.
* **`release`** acts where the robot is: go down to just above the resting height, open, come back up.
  Fails if not holding.
* **`readColor`** only at `station` (after `goTo station`): lowers the held cube over the sensor, reads,
  comes back up. Without a cube in hand it reads in place whatever is on the station.
  `color` is the matched taught colour or **`null`** if no taught colour is within tolerance; `nearest`
  is the closest one anyway; `certainty` = distance to the second closest minus to the closest (bigger is
  surer; -1 with only one colour taught).
* `grab`, `release`, `readColor` fail with `not above any location: goTo one first` if the robot is not
  above a place: never moved, stopped, or the last move failed. Nothing moves in that case.
* `grab`/`release` at `station` or `home` fail (`cannot grab at home`).
* The robot does not check what is in the world: it will happily `release` onto an empty tower base at
  level 2 (the cube drops 60 mm). Tracking levels is the agent's job.

### Completion (how to chain)

A motion request is **held open and answered when the motion has finished**:

| HTTP | body | meaning |
|---|---|---|
| 200 | `{"id","action","status":"completed","output":{…},…}` | done |
| 500 | `{"status":"failed","error":"<reason>",…}` | could not do it; robot state is consistent with the error |
| 409 | `{"status":"cancelled","error":"stopped"}` | stopped during the action |
| 409 | `{"status":"failed","error":"busy: goTo (action 13) is still running"}` | **refused**: another motion runs. Nothing was queued. |
| 409 | `{"status":"failed","error":"in setup: …"}` | refused: someone is using the robot's setup menu |
| 400 | `{"status":"failed","error":"<reason>"}` | bad input; nothing happened |
| 202 | job status + `Location` header | still running after 180 s; poll `Location` |

Every response to an accepted action carries `Location: /actions/<id>`.

**No queue.** One motion at a time; the robot is marked free *before* the answer is sent, so sending
the next action as soon as an answer arrives is always accepted. Instant actions (`stop`, `setLed`)
and property reads are answered immediately at any time.

Alternative without holding the connection:

* `POST /actions/<name>?async=true` (or header `Prefer: respond-async`) → `201` + `Location` right away
* `GET /actions/<id>` → status now; `GET /actions/<id>?wait=30` → answers when finished or after 30 s (max 120)
* `DELETE /actions/<id>` → stops it if running
* the last 24 actions are kept

### Job object

```json
{"id": 17, "action": "grab", "status": "completed", "href": "/actions/17",
 "output": {"location":"bay3","level":0,"gripper":71}, "startedMs": 120035, "durationMs": 6120}
```
(`input` is echoed when given; `error` is present when failed or cancelled; `startedMs` is the robot's uptime.)

### Error reasons (`error` field)

| reason | when |
|---|---|
| `nothing to grab at <place>[ level N]` | grab closed on nothing |
| `already holding a cube: release it first` | grab with a cube in hand |
| `not holding a cube` | release with an empty hand |
| `not above any location: goTo one first` | grab / release / readColor without a valid `goTo` |
| `goTo station first` | readColor elsewhere |
| `cannot grab at <place>`, `cannot release at <place>` | at `station` / `home` |
| `not calibrated: teach a position in the setup menu …` | no position taught yet |
| `colour sensor not responding` | sensor missing / I2C error |
| `no colours taught yet (setup menu …)` | readColor with no colours taught |
| `stopped` | button A, `stop`, `DELETE` |
| `joint N reached its limit`, `collision detected`, `target unreachable (no inverse kinematics solution)`, `no straight-line path to the target`, `robot error N` | from the Atom's error code (mapping taken from pymycobot; unverified on this unit) |
| `the robot did not reach the target (unreachable?)`, `move timed out` | stalled or > 20 s |
| `refusing to move: target is too close to the table` | safety guard |
| `no answer from the robot (is the Atom connected and powered?)` | serial link silent |
| `unknown location: …`, `level must be 0..N for <place>`, `give r, g, b (0..255), or mode: status` | input errors (400) |

## Properties — `GET /properties/<name>` (all read-only; `GET /properties` returns all)

* `status`:
  `{"state":"idle|busy|error|setup|offline","action":"grab","actionId":17,"phase":"descend",
  "target":{"location":"bay3","level":0},"at":{"location":"bay3","level":0}|null,"holding":true,
  "lastError":"…","calibrated":true,"colorSensor":true}`
* `lastColor`: `{"color":"red"|null,"certainty":0.18,"ageMs":5200}`
* `colors`: taught colour names, e.g. `["red","green","blue"]`. Possible names: red, green, blue,
  yellow, orange, purple, pink, cyan, white, black, brown, grey (taught on the robot).
* `led`: `{"mode":"status|manual","r","g","b"}`

## Events — `GET /events` (server-sent events)

Event `actionStatus`, data = job object, on every status change (pending, running, completed, failed,
cancelled).

## Example: move the cube in bay3 onto T1 (two cubes already there)

```
POST /actions/goTo     {"location":"bay3"}             → 200
POST /actions/grab                                     → 200 (or 500 "nothing to grab at bay3")
POST /actions/goTo     {"location":"station"}          → 200
POST /actions/readColor                                → 200 {"output":{"color":"red",…}}
POST /actions/goTo     {"location":"T1","level":2}     → 200
POST /actions/release                                  → 200
```
