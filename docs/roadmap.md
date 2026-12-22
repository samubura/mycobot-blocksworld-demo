# Roadmap (for the coding agent)

Work top to bottom; each step should end with something runnable and its tests passing.

## 1. Repository setup
- `git init`, `.gitignore` (PlatformIO `.pio/`, `firmware/include/secrets.h`, Gradle `build/`, `.gradle/`,
  IDE folders, Python caches).
- Root `settings.gradle.kts` with modules `clients:kotlin` (rename to `robot-client` if preferred) and
  `agent`; Kotlin JVM toolchain; version catalog.
- CI (optional): Gradle build + tests; firmware host tests (`firmware/tools/hostsim/run.sh`, needs
  ArduinoJson: fetch it in CI); `pio run` if PlatformIO is available.

## 2. Robot client module
- Turn `clients/kotlin/CobotThing.kt` into a Gradle module (deps: kotlinx-coroutines-core with the
  `future` helpers, kotlinx-serialization-json).
- Tests against a mock HTTP server: completed / failed / busy / cancelled / 202 long-poll.

## 3. Digital twin (`twin/`)
- Follow `docs/digital-twin.md`: firmware sources + host stubs + real HTTP server + virtual Atom (IK on
  the official URDF) + world model + three.js view with the M5 screen and buttons.
- First milestone: server only (no 3D), agent-facing API identical to the robot, world in a scenario
  file; second: 3D view; third: screen and buttons in the browser.

## 4. Agent (`agent/`)
- JaKtA project; one skill per robot action (see `agent-design.md`), implemented with the client.
- Beliefs for the world; goal = target towers; plans for exploring bays, reading colours, moving cubes,
  unstacking; failure handling.
- Run against the digital twin first, then the real robot.
- Configuration: robot URL (default `http://mycobot.local`), goal from a file or CLI.

## 5. Firmware follow-ups (after the bring-up checklist)
- Fix whatever the first ESP32 build and bring-up reveal; keep host tests in sync.
- Tune colour and gripper thresholds from measured numbers.
- Optional: OTA update (ArduinoOTA) so the firmware can be flashed over Wi-Fi.

## 6. Demo polish
- Pacing (speeds), LED colours for agent states, an operator script, a reset procedure for the cubes.

Open questions to ask the project owner when you reach them:
- How is the initial world given to the agent (operator input vs exploration)?
- What goals does the demo show (fixed scenario, audience-chosen tower)?
- Does the agent have its own screen/UI for the audience?
