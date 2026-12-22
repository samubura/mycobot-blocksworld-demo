// Maps ring locations to robot coordinates.
//
// Teach ONE pocket and everything else is computed: the printed ring is centred on the
// robot's axis, so a single taught pose fixes
//   - the rotation between the ring and the robot's base frame,
//   - the height offset (table -> robot z, including the gripper length), and
//   - the gripper orientation (rx, ry, rz) used everywhere.
// Teaching a second (or third) pocket refines it: the fit then also solves for a small
// offset of the ring centre, and the residual tells you how well the ring matches.
// Any single location can also be pinned to an exact taught pose ("override").
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include "config.h"

struct Pose {
  float v[6] = {0, 0, 0, 0, 0, 0};  // x, y, z (mm), rx, ry, rz (deg) in the robot's base frame
  float& operator[](int i) { return v[i]; }
  const float& operator[](int i) const { return v[i]; }
};

class Workspace {
 public:
  void load();
  void save() const;

  bool calibrated() const { return _nRefs > 0; }
  // Record the robot's current pose as "a cube held at grasp height in `location`"
  // (bay/tower: cube resting in the pocket, level 0; station: cube held over the sensor).
  String teachReference(int loc, const Pose& robotPose);
  String teachOverride(int loc, const Pose& robotPose);
  void clear();

  // Robot pose for the grasp point at table height `tableZ` above `loc`.
  bool poseAt(int loc, float tableZ, Pose& out) const;
  bool graspPose(int loc, int level, Pose& out) const;
  bool hoverPose(int loc, int level, Pose& out) const;
  // Point on the transit ring at the angle of `loc` (or of an arbitrary robot xy).
  bool transitPoseFor(int loc, Pose& out) const;
  bool transitPoseAt(float robotX, float robotY, Pose& out) const;
  void setTransitHeight(float tableZ) { _transitZ = tableZ; }
  void setYawSign(int s) { _yawSign = s; }
  float tableZ(float robotZ) const { return robotZ - _zOffset; }
  float robotZ(float tableZ) const { return tableZ + _zOffset; }
  bool robotToRing(float rx, float ry, float& x, float& y) const;
  bool ringToRobot(float x, float y, float& rx, float& ry) const;

  void toJson(JsonObject o) const;
  void locationsToJson(JsonArray a) const;

 private:
  void fit();
  struct Ref { int loc; Pose pose; };
  static constexpr int MAX_REFS = 4;
  Ref _refs[MAX_REFS];
  int _nRefs = 0;
  bool _hasOverride[cfg::NUM_LOCATIONS] = {};
  Pose _override[cfg::NUM_LOCATIONS];
  // fitted transform: robot = R(theta) * ring + t ; robot_z = table_z + zOffset
  float _theta = 0, _tx = 0, _ty = 0, _zOffset = 0, _residual = 0;
  float _rx = 180, _ry = 0, _rz = 0;   // gripper orientation taught at...
  float _refAngle = 0;                 // ...this polar angle (ring frame, rad)
  void orientAt(float ringX, float ringY, Pose& out) const;
  float _transitZ = cfg::TRANSIT_Z;
  int _yawSign = 1;
};

extern Workspace workspace;
