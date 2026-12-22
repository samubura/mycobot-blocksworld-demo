# Decisions (with the reasons)

Newest last. Change a decision only with the project owner; then add an entry instead of editing old ones.

1. **No camera; fixed places.** Cubes live in printed pockets (9 bays, 3 tower bases) and a colour
   station; the robot never needs vision. Colour is read by holding the cube over a TCS3472 facing up.
2. **Robot turned around** so the M5 screen faces the ring and the audience; the station sits in front
   of Grove port A so the 20 cm cable reaches.
3. **Places within reach**: picks at table height need r ≥ 160 mm, so bays at r 167/225, towers at 180,
   max 4 cubes per tower.
4. **Flat colour station**, sensor face up, cube held 1.5 mm above (not dropped): any cube rotation works
   and cable management is simple.
5. **Custom firmware on the M5 Basic** replaces Transponder (reflash Transponder to go back). It is a
   *blocksworld-specific* firmware, loaded for the demo.
6. **W3C WoT Thing over HTTP** with a Thing Description.
7. **Completion = the HTTP answer.** A motion request is answered only when the motion has finished, so
   the agent can chain skills by calling them in sequence ("extremely important" requirement).
8. **Teach one, compute the rest.** The ring is centred on the robot's axis, so one taught place gives
   rotation, height and gripper orientation; more places refine it.
9. **Responsibilities** (after a first version that mixed them): the firmware knows geometry, safe motion
   and its own state, and shows what it is doing; it keeps **no world model** and does no colour search;
   the agent owns beliefs, goals, plans and the colour ↔ position memory. The agent gives tower levels.
10. **API vocabulary**: `goTo(place, level)` stops *above*; `grab` / `release` act where the robot is;
    `readColor` at the station; plus `setLed`, `stop`. No low-level motion over the network.
11. **Setup on the robot** (screen + buttons): teach positions and colours, test positions, speed,
    gripper turn direction, gripper test. Network motions are refused while the menu is open.
12. **Simple screen**: state bar, current action and place in large letters, colour patch after a
    reading; redraw only on change. Screen language: **English**.
13. **No queue**: one motion at a time; a motion request during another is refused (`409 busy`).
    The robot is freed before the answer is sent, so immediate chaining works.
14. **Teach on the plate**: the taught pose is the open gripper resting on the plate around a pocket;
    grab height is derived (plate + 2 mm). Heights in firmware are fingertip heights.
15. **Colour tolerance**: each colour keeps up to 6 samples; a reading matches a colour only within a
    tolerance (≥ 0.06, or 1.5× the colour's own sample spread); otherwise `color: null`.
16. **Empty-grab detection** from the gripper's reported position after closing (threshold 8 of 100).
    The gripper has no dedicated signal; this must be verified on the real gripper.
