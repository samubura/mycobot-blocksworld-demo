# Reach and layout analysis

Scripts used to choose where the ring's places go. Not needed to print or run anything.

* `kin.py` — myCobot 280 M5 forward kinematics from Elephant's URDF (mm), joint limits.
* `ikfull.py` — numerical IK with the gripper pointing down (TCP 95 mm below the flange, base 15 mm high,
  8° joint margin): which radii and heights are reachable.
* `layout.py`, `layout2.py` — candidate layouts and the rotation-free clearance model (finger circle
  r 37 mm, hand circle r 50 mm).
* `pieces.py` — splitting the plate into pieces that fit a 235 × 235 mm bed.

Dependencies: numpy, scipy, shapely. Results are summarised in `docs/hardware.md`.
