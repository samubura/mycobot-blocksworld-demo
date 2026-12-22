# Agent design (to build in `agent/`)

This is a starting design, not code. The JaKtA DSL is not reproduced here on purpose: check the
current API at <https://jakta-bdi.github.io> and in <https://github.com/jakta-bdi/jakta> (Maven group
`it.unibo.jakta`) before writing agent code, and ask the project owner when in doubt.

## Skills (one per robot action)

| skill | robot call | succeeds when | typical failure → belief update |
|---|---|---|---|
| `goTo(place, level)` | `POST /actions/goTo` | robot above the place | unreachable / timeout → robot position unknown |
| `grab` | `POST /actions/grab` | cube in hand | `nothing to grab at X` → X is empty |
| `release` | `POST /actions/release` | cube left | `not holding a cube` → hand was empty |
| `readColor` | `POST /actions/readColor` | colour name or `null` | `null` → unknown colour (re-teach, or treat as "unknown") |
| `setLed(r,g,b)` | `POST /actions/setLed` | – | – |
| `stop` | `POST /actions/stop` | – | – |

`clients/kotlin/CobotThing.kt` already wraps each call as a suspend function returning
`ActionResult(ok, status, error, output, httpCode)`; it is the natural implementation of these skills.

Rules for skills:

* one skill = one HTTP call, awaited (the call returns when the robot is done);
* never fire two motion calls concurrently: the robot refuses the second (`409 busy`); a `409 busy`
  in a correct agent is a bug;
* `409 cancelled` means someone pressed STOP: suspend the plan and wait for the operator;
* `409 in setup` means someone is in the robot's menu: wait and retry later;
* a `500` with a reason is a normal outcome for the plan to handle.

## Beliefs

Suggested (names are illustrative):

* `at(Cube, Place, Level)` — where each cube is, if known
* `colour(Cube, Colour)` — learnt at the station
* `empty(Place)` / `height(Tower, N)` — derived or explicit
* `holding(Cube)` / `handEmpty`
* `robotAt(Place, Level)` — mirrors the robot's `status.at`

Initial world: the agent does not see. Options: start from a known arrangement entered by the
operator, or **explore**: for each bay, `goTo` + `grab`: success → read colour, put back or use; failure
→ bay empty.

## Goals and plans

* A goal is a target arrangement of colours on the towers, e.g. `tower(T1, [red, green, blue])`
  (bottom → top).
* Plan sketch for "put cube C on tower T": if C's place is unknown, find it (explore bays); then
  `goTo(place) → grab → goTo(T, height(T)) → release`; update beliefs.
* Reading colours: after `grab`, if the colour of the cube is unknown, `goTo(station) → readColor`
  before deciding where it goes.
* Unstacking: only the top cube of a tower can be grabbed: `goTo(T, height(T) − 1) → grab`.
* Failure handling: on `nothing to grab`, mark the place empty and re-plan; on motion errors, `goTo home`
  and ask the operator.

## Audience

The robot's screen already shows the current action and place. The agent can use `setLed` to signal its
own state (e.g. thinking, success, failure), and may have its own UI on the laptop (plan, beliefs) — the
robot does not display plans.

## Testing without the robot

Use the digital twin (`digital-twin.md`): it runs the firmware's own code, so the agent sees exactly the
robot's API and behaviour, with a scripted world.
