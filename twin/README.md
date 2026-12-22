# Digital twin (to build)

Design: `../docs/digital-twin.md`. In short: the real firmware sources run on the PC over a virtual
Atom (IK on the official URDF), a real HTTP server exposes the same robot API, and a three.js page shows
the robot, the ring, the cubes and the M5 screen.

`assets/mycobot_280_m5/` holds Elephant Robotics' official URDF and meshes of the myCobot 280 M5 with the
adaptive gripper (BSD-3, see `assets/mycobot_280_m5/SOURCE.md`).
