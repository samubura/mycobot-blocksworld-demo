# Ring generator

`cube_bank_v2.py` builds every printable part of the ring (v3 layout) from the robot's original yellow
mounting plate, and writes `positions.json`.

```sh
pip install manifold3d trimesh shapely matplotlib numpy
mkdir out && cd out
python ../cube_bank_v2.py ../../ring-v3/base_yellow_plate.3mf
```

It writes into the current folder: the plate pieces, `color_station.stl`, `cube_30mm.stl`, the fit
tests, `positions.json`, and `_asm_*.stl` assembly previews (not for printing).

Key parameters at the top of the script: pocket clearance `CLEAR`, dovetail clearance
`DOVETAIL["clear"]`, Technic pin hole `PIN_D`, sensor recess `UNIT_CLEAR`, seams `SEAMS`, station
position `STATION`. If you move places, update `firmware/include/config.h` and `docs/hardware.md` too.
