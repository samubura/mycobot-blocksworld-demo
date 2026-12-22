# Hardware facts

Everything measured or derived so far. Numbers marked *(design)* come from the model, not from a
measurement of the printed parts.

## Robot

* **myCobot 280 M5** (Elephant Robotics). Base: M5Stack Basic (ESP32), runs this repo's firmware in place
  of Elephant's Transponder. Head: M5 Atom with Elephant's closed AtomMain firmware (kinematics, servos,
  gripper, RGB LED).
* Basic ↔ Atom: `Serial2`, RX 16 / TX 17, 1 000 000 baud. Frame: `FE FE len cmd data… FA`, `len` =
  data length + 2; int16 big-endian; x,y,z × 10 (mm), angles × 100. Command codes used are in
  `firmware/src/CobotLink.h` (taken from pymycobot). Newer Atom firmware replies to every command, older
  only to queries; both are handled.
* `get_coords` frame: origin at the joint-1 frame (bottom of the robot), rotated relative to the ring;
  the firmware's calibration handles both.
* Coordinates' Euler convention (Elephant, pymycobot `tool_coords.py`): R = Rz(rz)·Ry(ry)·Rx(rx). If the
  real unit differs, the gripper turns the wrong way: setup → GRIPPER TURN → REVERSED.
* Joint limits used in the reach analysis (deg): ±168, ±140, ±150, ±150, −155…160, ±180, with 8° margin.
* The robot sits on the table edge, **turned so the M5 screen faces the ring** (and the audience).
* Square base 146 mm, 15 mm high; round robot base 92 mm. Mounting knobs 112 mm apart, 16 mm from the
  base edge; base edge 73 mm from the robot axis → knobs 57 mm from the axis.

## Gripper (Elephant adaptive gripper, plugged into the Atom)

* Max opening 40 mm (inside). Fingers 70 mm across the outside when open; whole hand 94 mm; ~70 mm deep
  including the servo box on the back.
* Fingertip 110 mm from the wrist when closed, 92 mm when open.
* Clearance model (rotation-free): open fingers = circle r 37 mm around the grasp point; whole hand =
  circle r 50 mm (matters only next to towers).
* Position reading 0 (closed) … 100 (open) via `GET_GRIPPER_VALUE`. Whether it is the real position
  (needed for empty-grab detection) is **unverified**.

## Colour sensor

* M5Stack Unit Color (TCS34725, I2C 0x29) in the Basic's **Grove port A** (red; SDA 21 / SCL 22), 20 cm
  cable. Port A is on the left when facing the screen.
* Unit geometry (M5Stack's STL): 24 × 32 × 8 mm, LEGO holes 16 mm apart 4 mm from centre toward the
  Grove end, oval window ~12 × 6 mm 8 mm from centre toward the other end.
* Firmware settings: ATIME 0xD6 (~101 ms), gain 4×, 4 readings averaged per read.

## Ring (hardware/ring-v3)

Frame: robot axis at (0,0), table z = 0, mm; +y toward the table edge; **x > 0 = bays = audience's
right**, x < 0 = towers = audience's left.

| place | x | y | r | notes |
|---|---|---|---|---|
| bay1 | 57.9 | −156.7 | 167 | inner arc |
| bay2 | 91.2 | −205.7 | 225 | outer arc |
| bay3 | 141.4 | −175.0 | 225 | |
| bay4 | 108.5 | −127.0 | 167 | |
| bay5 | 181.9 | −132.4 | 225 | |
| bay6 | 145.7 | −81.6 | 167 | |
| bay7 | 210.0 | −80.7 | 225 | |
| bay8 | 164.9 | −26.1 | 167 | |
| bay9 | 223.8 | −23.5 | 225 | |
| T1 | −105.8 | −145.6 | 180 | towers 72 mm apart, max 4 cubes |
| T2 | −154.3 | −92.7 | 180 | |
| T3 | −178.2 | −25.1 | 180 | |
| station | −28.7 | −162.5 | 165 | in front of Grove port A |
| home | 0 | −185 | 185 | parking on the travel ring (firmware only) |

Every pocket is turned so its sides face the robot axis (pocket yaw = polar angle).

Heights *(design)*: pocket floor 3.5 mm; pocket 4.5 mm deep (2 mm straight wall with 0.4 mm clearance,
2.5 mm 45° lead-in) → plate surface 8 mm; cube 30 mm; colour-station block top 20 mm, cube held with its
bottom 1.5 mm above it.

Firmware heights (fingertips, `config.h`): taught pose = open fingertips resting on the plate (8 mm);
grab at plate + 2 mm (level k adds 30·k); release 1 mm higher; hover = grab + 45 mm; travel at 160 mm
(a held cube clears a 4-cube tower) along the travel ring r = 185 mm.

Reach (URDF kinematics, gripper vertical, 8° joint margin): table-height picks need r ≥ 160 mm; up to
~250 mm reachable; a 4th tower cube reachable out to ~230 mm.

`positions.json` contains a field `grasp_z_mm` from an older convention (grasp point = cube bottom +
22 mm); the firmware does not use it.

## Printing

See `hardware/ring-v3/PRINTING.md`: PLA, 0.2 mm layers, ~0.5 kg total, largest piece 187 mm (235 mm
bed). Print the fit test first.
