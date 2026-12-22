# Bring-up checklist (things not yet verified on real hardware)

Tick these off on the real robot, in order. Record results (numbers!) next to each item and update
`hardware.md` / `config.h` with what you learn.

## Print
- [ ] Fit test: cube drops into the pocket without rattling; Technic pin holds; dovetail slides by hand.
- [ ] Ring assembled; robot turned with the screen toward the ring; knobs tight.

## Firmware build
- [ ] `pio run` compiles (first ESP32 build ever: expect a few fixes; keep `tools/hostsim` in sync).
- [ ] Flash; serial monitor shows the IP; `GET /.well-known/wot` returns the Thing Description.
- [ ] Screen shows OFFLINE → READY when the arm is powered (Atom answers on Serial2 at 1 Mbaud).
- [ ] `GET /properties/status` changes `at`/`state` as expected.

## Arm and protocol
- [ ] Coordinates read back correctly (move the limp arm in setup, watch `status` / info).
- [ ] Does this Atom firmware answer every command, or only queries? (both are handled; note which)
- [ ] `IS_IN_POSITION` and `IS_MOVING` behave as expected (moves complete promptly, no timeouts).
- [ ] Error codes from `GET_ERROR_INFO` match the mapping in `Skills.cpp::errorText`.

## Calibration
- [ ] Setup → TEACH POSITION bay5, gripper resting on the plate: saved.
- [ ] TEST POSITION on all bays, towers, station, home: above each, fingers square to the pocket.
- [ ] If the fingers turn the wrong way: GRIPPER TURN → REVERSED, retest. Note which one is right.
- [ ] DOWN at a few places: fingertips ~2 mm above the plate, not touching the pocket rim.
- [ ] Teach a second far place (T3 or bay9): fit error under 2 mm.

## Gripper
- [ ] GRIPPER TEST: value closed on nothing = ___; closed on a cube = ___. They must differ clearly;
      set `gripperEmptyBelow` between them (now 8). If equal, empty-grab detection does not work.
- [ ] Cube held firmly enough for travel; does not slip at FAST speed.

## Motion
- [ ] goTo every place at SLOW, then NORMAL: path stays clear of cubes and towers (4-cube tower too).
- [ ] grab / release in every bay and every tower level 0..3; release lands the cube in the pocket.
- [ ] STOP (button A and `stop`) halts the arm at once; next `grab` is refused until a `goTo`.
- [ ] Timing per action at NORMAL: goTo ___ s, grab ___ s, release ___ s, readColor ___ s.

## Colour
- [ ] Sensor found (info page).
- [ ] Teach each colour with 2–3 samples; read each cube 5 times: `distance` ___, `certainty` ___.
- [ ] Tune `COLOR_TOLERANCE_MIN` / `COLOR_BRIGHTNESS_WEIGHT` in `config.h` if needed.
- [ ] Room light changes (lights on/off): still recognised?

## Network
- [ ] `mycobot.local` resolves on the demo laptop.
- [ ] Held requests: a `goTo` answered only after the arm stops; next call accepted immediately.
- [ ] A second motion during a move → `409 busy`.
