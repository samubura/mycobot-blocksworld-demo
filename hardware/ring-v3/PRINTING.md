> In this repo: the generator is `../generator/cube_bank_v2.py` (run it from an empty folder:
> `python ../generator/cube_bank_v2.py ../ring-v3/base_yellow_plate.3mf`; it writes the STLs and
> positions.json into the current folder). "Bank pocket N" here is `bayN` in the firmware and API.
> The "Teaching positions" section at the end is superseded: the firmware teaches one pocket from its
> setup menu (see ../../firmware/README.md).

# Blocksworld cube ring for myCobot 280 (v3, from your measurements)

## Files

| File | What it is | Print |
|---|---|---|
| `fit_test.stl` + `dovetail_test_tab.stl` | one pocket, one LEGO Technic hole, one dovetail joint | first, ~30 min |
| `cube_30mm.stl` | chamfered 30 mm cube | x9 |
| `color_station.stl` | low block, holds the M5Stack Unit Color face up | 1 |
| `plate_mount.stl` | goes under two ears of the base (studs copied from your yellow plate) | 1, pads up |
| `plate_right.stl` | towers T1-T3 | 1 |
| `plate_center.stl` | colour station (pinned on with 2 LEGO Technic pins) | 1 |
| `plate_left1.stl` | bank pockets 1-4 and 6 | 1 |
| `plate_left2.stl` | bank pockets 5, 7, 8, 9 | 1 |
| `positions.json` | nominal position of every pocket (robot-centred) | - |
| `cube_bank_v2.py` | parametric source: `python cube_bank_v2.py base_yellow_plate.3mf` regenerates everything | - |

Largest piece 187 x 186 mm: fits the 235 x 235 bed with margin.

## Print settings (for whoever prints it)

* PLA, 0.2 mm layers, 3 walls, 4 top/bottom layers. No supports needed for any part.
* Plates and station: 15-20 % infill. Cubes: 30-40 % infill (a bit heavier = steadier towers).
* Plate pieces lie flat as exported (already rotated to fit). `plate_mount.stl` prints pads/studs up,
  exactly like the existing yellow plate.
* Turn on elephant's-foot compensation (or a first layer that isn't over-squished): the dovetails,
  pockets and pin holes are close fits.
* Approximate filament: plates ~330 g, station + tests ~25 g, 9 cubes ~150 g -> ~0.5 kg total.

### Print order

1. `fit_test.stl`, `dovetail_test_tab.stl`, one `cube_30mm.stl`, `color_station.stl` (~1.5 h total).
   Check: cube drops into the pocket without rattling; the tab slides into the dovetail slot by hand;
   a LEGO Technic friction pin pushes in firmly; the Unit Color drops into the station recess.
   If something is off, change `CLEAR`, `DOVETAIL["clear"]`, `PIN_D` or `UNIT_CLEAR` in
   `cube_bank_v2.py` and regenerate (`python cube_bank_v2.py base_yellow_plate.3mf`, needs the original yellow-plate file).
2. The five plate pieces.
3. The remaining 8 cubes.

## Measurements used

* knobs 112 mm apart, knob centre 16 mm from the base edge, base edge 73 mm from the robot axis
  -> knobs 57 mm from the axis (`D_STUD`)
* square base 146 mm, 15 mm high; round robot base 92 mm
* gripper: fingers 70 mm across the outside when open, whole hand 94 mm, ~70 mm deep incl. the servo box
* everything stays behind the robot (180 degrees): it sits on the table edge

## Layout (robot turned so the M5 screen faces the ring)

Reach computed from Elephant's own myCobot 280 kinematics with the gripper pointing straight down,
8 degrees of margin on every joint, base 15 mm high:

* table-height picks need **160 mm** or more from the axis; up to ~250 mm is reachable
* towers: a 4th cube can be placed out to ~230 mm -> towers at 180 mm, **max 4 cubes**

Seen by the audience from behind the ring:

* **towers on the left**: T1-T3 on r = 180 mm, 72 mm apart
* **bank on the right**: 9 pockets on two arcs, r = 167 mm and r = 225 mm, 59 mm apart, numbered 1-9 from the station outward
* **colour station in the middle**, r = 165 mm, directly in front of the M5's red Grove port: the 20 cm
  Grove cable reaches (cable path ~12 cm, groove in the plate)

Clearance model (rotation-free): open fingers = circle r 37 mm around the grasp point, whole hand =
circle r 50 mm (only matters next to towers). So the gripper can take cubes **at any rotation**,
including at the colour station.

## Pockets

4.5 mm deep: a 2 mm straight wall holds the cube to 0.4 mm per side, a 2.5 mm 45-degree slope above it
guides a cube released up to ~2.9 mm off target into place.

## Colour station (flat, sensor face up)

Sensor geometry from M5Stack's own 3D model of the Unit Color: 24 x 32 x 8 mm, LEGO holes 16 mm apart
near the Grove end, oval sensor window on the top face toward the other end.

The station is a 12 mm block. The sensor lies face up in a recess, Grove end toward the robot, plug
out through a slot straight into the cable groove. Two LEGO Technic friction pins go through the
sensor's holes and the station floor into the plate: the same two pins hold the sensor and the station.

Reading: the robot HOLDS the cube, at any rotation, centred over the sensor window with the bottom
~1.5 mm above the block (about 2.5 mm from the sensor face). Teach this pose by hand once, average a
few readings, and record the reference colours the same way.

## Assembly

1. Turn the robot so the M5 faces the ring. Mount piece under the two ears on the M5 side, tighten the knobs.
2. Slide the station piece's dovetails onto the mount, then the tower and bank pieces.
3. Colour station: push 2 LEGO Technic friction pins through the station floor into the plate (collar
   on the floor), drop the sensor onto them face up, plug in the cable and lay it in the groove.

## Before printing the big pieces

Print the fit test: cube drops in without rattling (`CLEAR`), Technic pin holds firmly (`PIN_D`),
dovetail slides in by hand (`DOVETAIL["clear"]`).

## Teaching positions

`positions.json`: robot-centred frame, z = 0 at the table, +y toward the yellow plate / table edge.
The robot's `get_coords` frame starts at the bottom of the robot (15 mm above the table) and is
rotated relative to this one. Teach two pockets by hand (e.g. bank 9 and T3), fit the rotation and
offset, compute the rest, then check each one once.
