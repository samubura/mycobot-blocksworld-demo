#include "Workspace.h"
#include <Preferences.h>

Workspace workspace;

using cfg::Kind;
using cfg::LOCATIONS;

// Fingertip height in a taught pose: the open gripper resting on the plate (bays, towers).
static float refTableZ(int loc) {
  return cfg::holdsCubes(LOCATIONS[loc].kind) ? cfg::TEACH_TOUCH_Z : cfg::graspZ(LOCATIONS[loc].kind, 0);
}

String Workspace::teachReference(int loc, const Pose& p) {
  if (loc < 0) return "unknown location";
  // replace an existing reference for the same location, else append (dropping the oldest if full)
  int slot = -1;
  for (int i = 0; i < _nRefs; i++)
    if (_refs[i].loc == loc) slot = i;
  if (slot < 0) {
    if (_nRefs == MAX_REFS) {
      for (int i = 1; i < MAX_REFS; i++) _refs[i - 1] = _refs[i];
      _nRefs--;
    }
    slot = _nRefs++;
  }
  _refs[slot] = {loc, p};
  fit();
  save();
  char msg[96];
  snprintf(msg, sizeof(msg), "calibrated from %d reference(s); rotation %.1f deg, residual %.1f mm", _nRefs,
           degrees(_theta), _residual);
  return String(msg);
}

String Workspace::teachOverride(int loc, const Pose& p) {
  if (loc < 0) return "unknown location";
  _hasOverride[loc] = true;
  _override[loc] = p;
  save();
  return String("pinned ") + LOCATIONS[loc].name;
}

void Workspace::clear() {
  _nRefs = 0;
  for (auto& h : _hasOverride) h = false;
  _theta = _tx = _ty = _zOffset = _residual = 0;
  save();
}

// One reference: ring centred on the robot axis -> pure rotation.
// Two or more: least-squares rigid 2-D fit (rotation + translation).
void Workspace::fit() {
  if (_nRefs == 0) return;
  if (_nRefs == 1) {
    const auto& L = LOCATIONS[_refs[0].loc];
    const Pose& p = _refs[0].pose;
    _theta = atan2f(p[1], p[0]) - atan2f(L.y, L.x);
    _tx = _ty = 0;
    _residual = fabsf(hypotf(p[0], p[1]) - hypotf(L.x, L.y));  // radius mismatch
  } else {
    float cxr = 0, cyr = 0, cxb = 0, cyb = 0;
    for (int i = 0; i < _nRefs; i++) {
      cxr += LOCATIONS[_refs[i].loc].x; cyr += LOCATIONS[_refs[i].loc].y;
      cxb += _refs[i].pose[0]; cyb += _refs[i].pose[1];
    }
    cxr /= _nRefs; cyr /= _nRefs; cxb /= _nRefs; cyb /= _nRefs;
    float sxx = 0, sxy = 0, syx = 0, syy = 0;
    for (int i = 0; i < _nRefs; i++) {
      float ax = LOCATIONS[_refs[i].loc].x - cxr, ay = LOCATIONS[_refs[i].loc].y - cyr;
      float bx = _refs[i].pose[0] - cxb, by = _refs[i].pose[1] - cyb;
      sxx += ax * bx; sxy += ax * by; syx += ay * bx; syy += ay * by;
    }
    _theta = atan2f(sxy - syx, sxx + syy);
    float c = cosf(_theta), s = sinf(_theta);
    _tx = cxb - (c * cxr - s * cyr);
    _ty = cyb - (s * cxr + c * cyr);
    float sum = 0;
    for (int i = 0; i < _nRefs; i++) {
      float x, y;
      ringToRobot(LOCATIONS[_refs[i].loc].x, LOCATIONS[_refs[i].loc].y, x, y);
      sum += sq(x - _refs[i].pose[0]) + sq(y - _refs[i].pose[1]);
    }
    _residual = sqrtf(sum / _nRefs);
  }
  float z = 0;
  for (int i = 0; i < _nRefs; i++) z += _refs[i].pose[2] - refTableZ(_refs[i].loc);
  _zOffset = z / _nRefs;
  const Ref& last = _refs[_nRefs - 1];  // gripper orientation: the most recent teach
  _rx = last.pose[3]; _ry = last.pose[4]; _rz = last.pose[5];
  _refAngle = atan2f(LOCATIONS[last.loc].y, LOCATIONS[last.loc].x);
}

// Every pocket square is turned to face the robot axis (its yaw = its polar angle), so the gripper must turn
// with it: orientation = the taught one, rotated about the vertical by the difference in polar angle.
// Coords use Elephant's convention R = Rz(rz) * Ry(ry) * Rx(rx) (pymycobot tool_coords.py); the J6 angle
// then stays about the same everywhere, only J1 swings.
void Workspace::orientAt(float ringX, float ringY, Pose& out) const {
  float d = (atan2f(ringY, ringX) - _refAngle) * _yawSign;
  float a[3] = {float(radians(_rx)), float(radians(_ry)), float(radians(_rz))};
  float sa[3], ca[3];
  for (int k = 0; k < 3; k++) { sa[k] = sinf(a[k]); ca[k] = cosf(a[k]); }
  // first column and last row of R_ref are all we need to get the Euler angles back
  float r00 = ca[2] * ca[1], r10 = sa[2] * ca[1], r20 = -sa[1];
  float r01 = ca[2] * sa[1] * sa[0] - sa[2] * ca[0], r11 = sa[2] * sa[1] * sa[0] + ca[2] * ca[0];
  float r02 = ca[2] * sa[1] * ca[0] + sa[2] * sa[0], r12 = sa[2] * sa[1] * ca[0] - ca[2] * sa[0];
  float cd = cosf(d), sd = sinf(d);
  // R = Rz(d) * R_ref: rows 0 and 1 rotate, row 2 stays
  float n00 = cd * r00 - sd * r10, n10 = sd * r00 + cd * r10;
  float n01 = cd * r01 - sd * r11, n11 = sd * r01 + cd * r11;
  float n02 = cd * r02 - sd * r12, n12 = sd * r02 + cd * r12;
  float rz = atan2f(n10, n00);
  float cr = cosf(rz), sr = sinf(rz);
  float ry = atan2f(-r20, cr * n00 + sr * n10);
  float rx = atan2f(sr * n02 - cr * n12, -sr * n01 + cr * n11);
  out[3] = degrees(rx);
  out[4] = degrees(ry);
  out[5] = degrees(rz);
}

bool Workspace::ringToRobot(float x, float y, float& rx, float& ry) const {
  float c = cosf(_theta), s = sinf(_theta);
  rx = c * x - s * y + _tx;
  ry = s * x + c * y + _ty;
  return calibrated();
}

bool Workspace::robotToRing(float rx, float ry, float& x, float& y) const {
  float c = cosf(_theta), s = sinf(_theta);
  float dx = rx - _tx, dy = ry - _ty;
  x = c * dx + s * dy;
  y = -s * dx + c * dy;
  return calibrated();
}

bool Workspace::poseAt(int loc, float tableZ, Pose& out) const {
  if (loc < 0 || !calibrated()) return false;
  if (_hasOverride[loc]) {
    out = _override[loc];
    out[2] += tableZ - refTableZ(loc);
    return true;
  }
  ringToRobot(LOCATIONS[loc].x, LOCATIONS[loc].y, out[0], out[1]);
  out[2] = robotZ(tableZ);
  orientAt(LOCATIONS[loc].x, LOCATIONS[loc].y, out);
  return true;
}

bool Workspace::graspPose(int loc, int level, Pose& out) const {
  return poseAt(loc, cfg::graspZ(LOCATIONS[loc].kind, level), out);
}

bool Workspace::hoverPose(int loc, int level, Pose& out) const {
  return poseAt(loc, cfg::graspZ(LOCATIONS[loc].kind, level) + cfg::HOVER_CLEARANCE, out);
}

bool Workspace::transitPoseAt(float robotX, float robotY, Pose& out) const {
  if (!calibrated()) return false;
  float x, y;
  robotToRing(robotX, robotY, x, y);
  float r = hypotf(x, y);
  if (r < 1) { x = 0; y = -1; r = 1; }
  ringToRobot(x / r * cfg::TRANSIT_RADIUS, y / r * cfg::TRANSIT_RADIUS, out[0], out[1]);
  out[2] = robotZ(_transitZ);
  orientAt(x, y, out);
  return true;
}

bool Workspace::transitPoseFor(int loc, Pose& out) const {
  Pose p;
  if (!poseAt(loc, 0, p)) return false;
  return transitPoseAt(p[0], p[1], out);
}

void Workspace::toJson(JsonObject o) const {
  o["calibrated"] = calibrated();
  o["references"] = _nRefs;
  o["rotationDeg"] = degrees(_theta);
  JsonArray off = o["offsetMm"].to<JsonArray>();
  off.add(_tx);
  off.add(_ty);
  o["zOffsetMm"] = _zOffset;
  o["residualMm"] = _residual;
  JsonArray orient = o["gripperOrientation"].to<JsonArray>();
  orient.add(_rx); orient.add(_ry); orient.add(_rz);
  JsonArray refs = o["taught"].to<JsonArray>();
  for (int i = 0; i < _nRefs; i++) {
    JsonObject r = refs.add<JsonObject>();
    r["location"] = LOCATIONS[_refs[i].loc].name;
    JsonArray p = r["pose"].to<JsonArray>();
    for (int k = 0; k < 6; k++) p.add(_refs[i].pose[k]);
  }
}

void Workspace::locationsToJson(JsonArray a) const {
  for (int i = 0; i < cfg::NUM_LOCATIONS; i++) {
    const auto& L = LOCATIONS[i];
    JsonObject o = a.add<JsonObject>();
    o["name"] = L.name;
    o["kind"] = L.kind == Kind::Bay ? "bay" : L.kind == Kind::Tower ? "tower" : L.kind == Kind::Station ? "station" : "home";
    o["maxLevel"] = cfg::maxLevel(L.kind);
    JsonArray ring = o["ring"].to<JsonArray>();
    ring.add(L.x);
    ring.add(L.y);
    o["pinned"] = _hasOverride[i];
    Pose p;
    if (graspPose(i, 0, p)) {
      JsonArray g = o["graspPose"].to<JsonArray>();
      for (int k = 0; k < 6; k++) g.add(roundf(p[k] * 10) / 10);
    }
  }
}

void Workspace::save() const {
  JsonDocument d;
  JsonArray refs = d["refs"].to<JsonArray>();
  for (int i = 0; i < _nRefs; i++) {
    JsonObject r = refs.add<JsonObject>();
    r["l"] = _refs[i].loc;
    JsonArray p = r["p"].to<JsonArray>();
    for (int k = 0; k < 6; k++) p.add(_refs[i].pose[k]);
  }
  JsonObject ov = d["ovr"].to<JsonObject>();
  for (int i = 0; i < cfg::NUM_LOCATIONS; i++)
    if (_hasOverride[i]) {
      JsonArray p = ov[LOCATIONS[i].name].to<JsonArray>();
      for (int k = 0; k < 6; k++) p.add(_override[i][k]);
    }
  String s;
  serializeJson(d, s);
  Preferences prefs;
  prefs.begin("bw-cal", false);
  prefs.putString("cal", s);
  prefs.end();
}

void Workspace::load() {
  Preferences prefs;
  prefs.begin("bw-cal", true);
  String s = prefs.getString("cal", "{}");
  prefs.end();
  JsonDocument d;
  if (deserializeJson(d, s)) return;
  _nRefs = 0;
  for (JsonObject r : d["refs"].as<JsonArray>()) {
    if (_nRefs >= MAX_REFS) break;
    int loc = r["l"] | -1;
    if (loc < 0 || loc >= cfg::NUM_LOCATIONS) continue;
    Pose p;
    for (int k = 0; k < 6; k++) p[k] = r["p"][k] | 0.0f;
    _refs[_nRefs++] = {loc, p};
  }
  for (JsonPair kv : d["ovr"].as<JsonObject>()) {
    int loc = cfg::findLocation(kv.key().c_str());
    if (loc < 0) continue;
    _hasOverride[loc] = true;
    for (int k = 0; k < 6; k++) _override[loc][k] = kv.value()[k] | 0.0f;
  }
  fit();
}
