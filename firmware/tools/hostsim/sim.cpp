// Host simulation: a fake Atom on Serial2, the real motion task, queue and request completion.
#include <cassert>
#include <map>
#include <set>
#include <thread>
#include "Actions.h"
#include "CobotLink.h"
#include "State.h"
#include "Workspace.h"
#include "config.h"

const char* HOSTNAME_STR = "mycobot";

// ---------------- fake Atom
struct FakeAtom {
  std::mutex m;
  float coords[6] = {0, -180, 175, 180, 0, 0};
  float target[6];
  uint32_t moveEnd = 0;
  bool moving = false;
  int grip = 100;            // open
  std::set<std::pair<int, int>> cubes;   // (location, level)
  std::vector<uint8_t> frame;
  std::vector<std::string> log;
  bool trueTransform = true;
  int stopped = 0;

  static int i16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
  static void put(std::vector<uint8_t>& v, int x) { v.push_back((x >> 8) & 0xFF); v.push_back(x & 0xFF); }
  void reply(uint8_t cmd, const std::vector<uint8_t>& d) {
    std::vector<uint8_t> f = {0xFE, 0xFE, (uint8_t)(d.size() + 2), cmd};
    f.insert(f.end(), d.begin(), d.end());
    f.push_back(0xFA);
    Serial2.push(f.data(), f.size());
  }
  void tick() {
    if (moving && millis() >= moveEnd) {
      moving = false;
      memcpy(coords, target, sizeof coords);
    }
  }
  // which (loc, level) is the grasp point at, if any
  bool atCube(int& loc, int& level) {
    float x, y;
    workspace.robotToRing(coords[0], coords[1], x, y);
    float tz = workspace.tableZ(coords[2]);
    for (int i = 0; i < cfg::NUM_LOCATIONS; i++)
      for (int lv = 0; lv <= cfg::maxLevel(cfg::LOCATIONS[i].kind); lv++)
        if (hypotf(x - cfg::LOCATIONS[i].x, y - cfg::LOCATIONS[i].y) < 4 && fabsf(tz - cfg::graspZ(cfg::LOCATIONS[i].kind, lv)) < 3) {
          loc = i; level = lv; return true;
        }
    return false;
  }
  void handle(const std::vector<uint8_t>& f) {
    std::lock_guard<std::mutex> l(m);
    tick();
    uint8_t cmd = f[3];
    const uint8_t* d = &f[4];
    std::vector<uint8_t> r;
    char buf[160];
    switch (cmd) {
      case proto::GET_COORDS:
        for (int i = 0; i < 3; i++) put(r, lroundf(coords[i] * 10));
        for (int i = 3; i < 6; i++) put(r, lroundf(coords[i] * 100));
        reply(cmd, r); break;
      case proto::GET_ANGLES: for (int i = 0; i < 6; i++) put(r, 0); reply(cmd, r); break;
      case proto::SEND_COORDS: {
        for (int i = 0; i < 3; i++) target[i] = i16(d + 2 * i) / 10.0f;
        for (int i = 3; i < 6; i++) target[i] = i16(d + 2 * i) / 100.0f;
        moving = true; moveEnd = millis() + 60;
        float x, y; workspace.robotToRing(target[0], target[1], x, y);
        snprintf(buf, sizeof buf, "move %-6s ring r=%5.1f ang=%6.1f  table z=%5.1f  rz=%6.1f", d[13] ? "linear" : "joint",
                 hypotf(x, y), degrees(atan2f(y, x)), workspace.tableZ(target[2]), target[5]);
        log.push_back(buf);
        reply(cmd, {1}); break;
      }
      case proto::IS_IN_POSITION: {
        float c[6]; bool in = true;
        for (int i = 0; i < 3; i++) { c[i] = i16(d + 2 * i) / 10.0f; if (fabsf(c[i] - coords[i]) > 1) in = false; }
        reply(cmd, {(uint8_t)in}); break;
      }
      case proto::IS_MOVING: reply(cmd, {(uint8_t)moving}); break;
      case proto::GET_ERROR_INFO: reply(cmd, {0}); break;
      case proto::STOP: moving = false; stopped++; reply(cmd, {1}); log.push_back("STOP"); break;
      case proto::SET_GRIPPER_STATE: {
        int loc, level;
        if (d[0] == 1) {   // close
          if (atCube(loc, level) && cubes.count({loc, level})) {
            cubes.erase({loc, level}); grip = 30;
            log.push_back(std::string("grip cube at ") + cfg::LOCATIONS[loc].name + " L" + std::to_string(level));
          } else { grip = 0; log.push_back("grip: nothing"); }
        } else {
          if (grip > 5 && grip < 100) {
            // releasing: the cube rests where the gripper is (1 mm gap allowed)
            float tz = workspace.tableZ(coords[2]) - cfg::PLACE_RELEASE_GAP;
            float save = coords[2]; coords[2] = workspace.robotZ(tz);
            if (atCube(loc, level)) { cubes.insert({loc, level}); log.push_back(std::string("release at ") + cfg::LOCATIONS[loc].name + " L" + std::to_string(level)); }
            else log.push_back("release: DROPPED IN THE AIR");
            coords[2] = save;
          }
          grip = 100;
        }
        reply(cmd, {1}); break;
      }
      case proto::GET_GRIPPER_VALUE: reply(cmd, {(uint8_t)grip}); break;
      default: reply(cmd, {1}); break;   // power on, colour, ...
    }
  }
} atom;

struct Req : AsyncWebServerRequest {};

std::pair<int, String> call(const char* name, const char* input = "{}", bool wait = true) {
  const ActionSpec* spec = findSpec(name, false);
  JsonDocument in; deserializeJson(in, input);
  String err;
  JobPtr job = actions::submit(*spec, in.as<JsonVariantConst>(), err);
  if (!job) return {actions::refusalCode(err), err};
  if (job->finished()) { JsonDocument d; job->toJson(d.to<JsonObject>()); String s; serializeJson(d, s); return {job->httpCode, s}; }
  if (!wait) return {201, String(job->id)};
  auto req = std::make_shared<Req>();
  actions::answerWhenDone(job, req, 60000);
  while (!req->sentCode) { actions::serviceWaiters(); delay(5); }
  return {req->sentCode, req->sentBody};
}

void dumpLog() {
  std::lock_guard<std::mutex> l(atom.m);
  for (auto& s : atom.log) printf("      %s\n", s.c_str());
  atom.log.clear();
}

int loc(const char* n) { return cfg::findLocation(n); }

int main() {
  initState();
  Serial2.onWrite = [](uint8_t b) {
    atom.frame.push_back(b);
    auto& f = atom.frame;
    while (f.size() >= 2 && !(f[0] == 0xFE && f[1] == 0xFE)) f.erase(f.begin());
    if (f.size() >= 4 && f.size() == (size_t)f[2] + 3) { std::vector<uint8_t> fr = f; f.clear(); atom.handle(fr); }
  };
  cobot.begin(Serial2, 16, 17, 1000000);

  // calibrate with the true pose of bay5 (robot turned around: 185 deg)
  float th = radians(185.0f);
  int b5 = loc("bay5");
  Pose ref;
  ref[0] = cosf(th) * cfg::LOCATIONS[b5].x - sinf(th) * cfg::LOCATIONS[b5].y;
  ref[1] = sinf(th) * cfg::LOCATIONS[b5].x + cosf(th) * cfg::LOCATIONS[b5].y;
  ref[2] = cfg::TEACH_TOUCH_Z - 14; ref[3] = 180; ref[5] = -40;   // taught resting on the plate
  workspace.teachReference(b5, ref);
  float x, y; workspace.ringToRobot(0, -185, x, y);
  atom.coords[0] = x; atom.coords[1] = y; atom.coords[2] = workspace.robotZ(cfg::TRANSIT_Z);
  atom.cubes = {{loc("bay1"), 0}, {loc("bay3"), 0}, {loc("bay6"), 0}};
  actions::begin();
  { StateLock l; robotState.mode = Mode::Idle; }

  auto expect = [](const char* what, std::pair<int, String> r, int code) {
    String body = r.second;
    int e = body.indexOf("\"error\":");
    printf("%-30s -> %d %s\n", what, r.first, e >= 0 ? body.substring(e).c_str() : r.first < 300 ? "ok" : body.c_str());
    dumpLog();
    assert(r.first == code);
  };
  uint32_t t0 = millis();
  expect("grab before any goTo", call("grab"), 500);
  expect("goTo bay1", call("goTo", "{\"location\":\"bay1\"}"), 200);
  expect("grab", call("grab"), 200);
  expect("goTo station", call("goTo", "{\"location\":\"station\"}"), 200);
  expect("readColor (no sensor here)", call("readColor"), 500);
  expect("goTo T1 level 0", call("goTo", "{\"location\":\"T1\",\"level\":0}"), 200);
  expect("release", call("release"), 200);
  expect("goTo bay2 (empty)", call("goTo", "{\"location\":\"bay2\"}"), 200);
  expect("grab", call("grab"), 500);
  expect("release (hand empty)", call("release"), 500);
  expect("goTo bay5 level 2", call("goTo", "{\"location\":\"bay5\",\"level\":2}"), 400);
  expect("goTo home", call("goTo", "{\"location\":\"home\"}"), 200);
  expect("grab at home", call("grab"), 500);
  printf("sync part took %u ms\n", (unsigned)(millis() - t0));

  // no queue: while a move runs, the next motion is refused; stop and status still answer
  auto first = call("goTo", "{\"location\":\"bay3\"}", false);
  expect("goTo while another runs", call("goTo", "{\"location\":\"T1\"}"), 409);
  expect("grab while it runs", call("grab"), 409);
  expect("setLed while it runs", call("setLed", "{\"mode\":\"status\"}"), 200);
  JobPtr jf = actions::find(first.second.toInt());
  auto req = std::make_shared<Req>();
  actions::answerWhenDone(jf, req, 60000);
  while (!req->sentCode) { actions::serviceWaiters(); delay(5); }
  expect("...the first goTo finishes", {req->sentCode, req->sentBody}, 200);
  // the next call, sent the moment the answer arrives, is accepted
  expect("grab right after", call("grab"), 200);
  expect("goTo T1 level 1", call("goTo", "{\"location\":\"T1\",\"level\":1}"), 200);
  expect("release", call("release"), 200);

  // stop in the middle of a move
  auto c = call("goTo", "{\"location\":\"bay6\"}", false);
  delay(150);
  call("stop");
  JobPtr jc = actions::find(c.second.toInt());
  while (!jc->finished()) delay(5);
  printf("%-30s -> %s (%d) %s\n", "goTo bay6 + stop", jc->status.c_str(), jc->httpCode, jc->error.c_str());
  dumpLog();
  assert(jc->status == "cancelled" && jc->httpCode == 409);
  expect("grab after stop", call("grab"), 500);

  // network actions are refused while the setup menu is open; stop and LED still work
  { StateLock l; robotState.mode = Mode::Setup; }
  expect("goTo during setup", call("goTo", "{\"location\":\"bay1\"}"), 409);
  expect("setLed during setup", call("setLed", "{\"r\":0,\"g\":0,\"b\":255}"), 200);
  { StateLock l; robotState.mode = Mode::Idle; }

  assert(atom.cubes.count({loc("T1"), 0}) && atom.cubes.count({loc("T1"), 1}));
  puts("SIM OK");
  return 0;
}
