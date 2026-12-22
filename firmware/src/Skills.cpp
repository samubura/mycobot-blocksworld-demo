// The actions the Thing offers, in the vocabulary of blocksworld:
//   goTo X level Y  -> travel and stop ABOVE that spot (hand as it is)
//   grab            -> where it is: open, go down, close, come back up
//   release         -> where it is: go down, open, come back up
//   readColor       -> at the colour station: hold the cube over the sensor, read, come back up
//   setLed, stop
// The robot only knows where IT is and whether its hand holds a cube; what is where is the agent's business.
#include <M5Unified.h>
#include "Actions.h"
#include "CobotLink.h"
#include "ColorSensor.h"
#include "State.h"
#include "Workspace.h"
#include "config.h"

using cfg::Kind;
using cfg::LOCATIONS;

namespace {

// ------------------------------------------------------------------ helpers
const char* NOT_CALIBRATED = "not calibrated: teach a position in the setup menu on the robot's screen";
void setPhase(const char* phase, int loc = -1, int level = 0) {
  StateLock l;
  robotState.phase = phase;
  if (loc >= 0) {
    robotState.targetLoc = loc;
    robotState.targetLevel = level;
  }
}

void setPose(const Pose& p) {
  StateLock l;
  robotState.pose = p;
  robotState.poseValid = true;
}

bool currentPose(Pose& p) {
  for (int i = 0; i < 3; i++)
    if (cobot.getCoords(p.v)) {
      setPose(p);
      return true;
    }
  return false;
}

float dist3(const Pose& a, const Pose& b) { return sqrtf(sq(a[0] - b[0]) + sq(a[1] - b[1]) + sq(a[2] - b[2])); }

String errorText(int e) {
  if (e >= 1 && e <= 6) return String("joint ") + e + " reached its limit";
  if (e >= 16 && e <= 19) return "collision detected";
  if (e == 32) return "target unreachable (no inverse kinematics solution)";
  if (e == 33 || e == 34) return "no straight-line path to the target";
  return String("robot error ") + e;
}

// Sends a Cartesian move and waits until the robot has arrived. Returns "" or an error.
String move(const Pose& p, int speed, bool linear) {
  if (actions::aborted()) return "stopped";
  if (workspace.calibrated() && workspace.tableZ(p[2]) < cfg::MIN_TABLE_Z - 0.5f)
    return "refusing to move: target is too close to the table";
  cobot.sendCoords(p.v, speed, linear);
  uint32_t t0 = millis(), stillSince = 0;
  delay(120);
  int i = 0;
  while (millis() - t0 < cfg::MOVE_TIMEOUT_MS) {
    if (actions::aborted()) {
      cobot.stop();
      return "stopped";
    }
    if (cobot.isInPosition(p.v) == 1) {
      Pose c;
      if (cobot.getCoords(c.v)) setPose(c);
      return "";
    }
    if (++i % 3 == 0) {
      Pose c;
      int moving = cobot.isMoving();
      if (cobot.getCoords(c.v)) {
        setPose(c);
        if (dist3(c, p) < cfg::ARRIVE_TOLERANCE_MM && moving == 0) return "";
      }
      if (moving == 0) {
        if (!stillSince) stillSince = millis();
        if (millis() - stillSince > 1500) {
          int e = cobot.errorInfo();
          return e > 0 ? errorText(e) : String("the robot did not reach the target (unreachable?)");
        }
      } else {
        stillSince = 0;
      }
    }
    delay(40);
  }
  return "move timed out";
}

// Up from where we are, out/in to the transit ring, around it, then to the hover point.
String travelTo(const Pose& target, int loc) {
  Pose cur;
  if (!currentPose(cur)) return "no answer from the robot (is the Atom connected and powered?)";
  if (hypotf(cur[0] - target[0], cur[1] - target[1]) < 15.0f) return move(target, settings.speedApproach(), true);
  setPhase("travel");
  String e;
  float transitZ = workspace.robotZ(settings.transitHeight);
  if (cur[2] < transitZ - 2.0f) {  // straight up to travel height first: towers stand right under the ring
    Pose up = cur;
    up[2] = transitZ;
    if ((e = move(up, settings.speedApproach(), true)) != "") return e;
  }
  Pose t1, t2;
  workspace.transitPoseAt(cur[0], cur[1], t1);
  if ((e = move(t1, settings.speedApproach(), true)) != "") return e;
  if (loc >= 0) workspace.transitPoseFor(loc, t2);
  else workspace.transitPoseAt(target[0], target[1], t2);
  if (hypotf(t2[0] - t1[0], t2[1] - t1[1]) > 5.0f)
    if ((e = move(t2, settings.speedTravel(), false)) != "") return e;  // joint move: an arc around the base
  return move(target, settings.speedApproach(), true);
}

String travelToHover(int loc, int level) {
  Pose hover;
  if (!workspace.hoverPose(loc, level, hover)) return NOT_CALIBRATED;
  setPhase("travel", loc, level);
  return travelTo(hover, loc);
}

int gripperNow() {
  int g = cobot.getGripperValue();
  StateLock l;
  robotState.gripper = g;
  return g;
}

bool holdingSomething() {
  int g = gripperNow();
  bool tracked;
  {
    StateLock l;
    tracked = robotState.holding;
  }
  if (g < 0) return tracked;           // no reading: trust what we know
  return tracked && g >= settings.gripperEmptyBelow;
}

void setHolding(bool h) {
  StateLock l;
  robotState.holding = h;
}


void setAt(int loc, int level) {
  StateLock l;
  robotState.atLoc = loc;
  robotState.atLevel = level;
}

// Where the robot is, for grab / release / readColor. "" or an error.
String whereAmI(int& loc, int& level) {
  StateLock l;
  loc = robotState.atLoc;
  level = robotState.atLevel;
  return loc < 0 ? "not above any location: goTo one first" : "";
}

String locName(int loc, int level) {
  String s = LOCATIONS[loc].name;
  if (LOCATIONS[loc].kind == Kind::Tower) s += String(" level ") + level;
  return s;
}

// A move failed or was stopped half-way: the robot is no longer known to be above a place.
String lost(const String& e) {
  setAt(-1, 0);
  return e;
}

void putWhere(JsonObject out, int loc, int level) {
  out["location"] = LOCATIONS[loc].name;
  out["level"] = level;
}

// ------------------------------------------------------------------ input checks
String vGoTo(JsonVariantConst in) {
  int loc = cfg::findLocation(in["location"] | "");
  if (loc < 0) return "unknown location: bay1..bay9, T1..T3, station, home";
  int level = in["level"] | 0;
  int maxL = cfg::maxLevel(LOCATIONS[loc].kind);
  if (level < 0 || level > maxL) return String("level must be 0..") + maxL + " for " + LOCATIONS[loc].name;
  return "";
}
String vNone(JsonVariantConst) { return ""; }
String vLed(JsonVariantConst in) {
  if (strcmp(in["mode"] | "", "status") == 0) return "";
  for (const char* k : {"r", "g", "b"})
    if (!in[k].is<int>() || (int)in[k] < 0 || (int)in[k] > 255) return "give r, g, b (0..255), or mode: status";
  return "";
}

// ------------------------------------------------------------------ motion actions (motion task)
String rGoTo(JsonVariantConst in, JsonObject out) {
  int loc = cfg::findLocation(in["location"] | ""), level = in["level"] | 0;
  if (!workspace.calibrated()) return NOT_CALIBRATED;
  setAt(-1, 0);                       // in between until we arrive
  setPhase("travel", loc, level);
  String e;
  if (LOCATIONS[loc].kind == Kind::Home) {
    Pose p;
    workspace.transitPoseFor(loc, p);
    e = travelTo(p, loc);
  } else {
    e = travelToHover(loc, level);
  }
  if (!e.isEmpty()) return e;
  setAt(loc, level);
  putWhere(out, loc, level);
  return "";
}

String rGrab(JsonVariantConst, JsonObject out) {
  int loc, level;
  String e = whereAmI(loc, level);
  if (!e.isEmpty()) return e;
  if (!cfg::holdsCubes(LOCATIONS[loc].kind)) return String("cannot grab at ") + LOCATIONS[loc].name;
  if (holdingSomething()) return "already holding a cube: release it first";
  setPhase("open", loc, level);
  cobot.gripperOpen(settings.gripperSpeed);
  delay(500);
  Pose grasp, hover;
  workspace.graspPose(loc, level, grasp);
  workspace.hoverPose(loc, level, hover);
  setPhase("descend");
  if ((e = move(grasp, settings.speedFine(), true)) != "") return lost(e);
  setPhase("grip");
  cobot.gripperClose(settings.gripperSpeed);
  delay(900);
  int g = gripperNow();
  bool empty = g >= 0 && g < settings.gripperEmptyBelow;
  if (empty) {
    cobot.gripperOpen(settings.gripperSpeed);
    delay(400);
  } else {
    setHolding(true);
  }
  setPhase("lift");
  String lift = move(hover, settings.speedFine(), true);
  putWhere(out, loc, level);
  out["gripper"] = g;
  if (empty) return String("nothing to grab at ") + locName(loc, level);
  if (!lift.isEmpty()) setAt(-1, 0);
  return lift;
}

String rRelease(JsonVariantConst, JsonObject out) {
  int loc, level;
  String e = whereAmI(loc, level);
  if (!e.isEmpty()) return e;
  if (!cfg::holdsCubes(LOCATIONS[loc].kind)) return String("cannot release at ") + LOCATIONS[loc].name;
  if (!holdingSomething()) return "not holding a cube";
  Pose down, hover;
  workspace.graspPose(loc, level, down);
  down[2] += cfg::PLACE_RELEASE_GAP;
  workspace.hoverPose(loc, level, hover);
  setPhase("descend", loc, level);
  if ((e = move(down, settings.speedFine(), true)) != "") return lost(e);
  setPhase("open");
  cobot.gripperOpen(settings.gripperSpeed);
  delay(700);
  setHolding(false);
  setPhase("lift");
  putWhere(out, loc, level);
  e = move(hover, settings.speedFine(), true);
  if (!e.isEmpty()) setAt(-1, 0);
  return e;
}

String rReadColor(JsonVariantConst, JsonObject out) {
  int loc, level;
  String e = whereAmI(loc, level);
  if (!e.isEmpty()) return e;
  if (LOCATIONS[loc].kind != Kind::Station) return "goTo station first";
  bool holding = holdingSomething();
  Pose hold, hover;
  workspace.graspPose(loc, 0, hold);
  workspace.hoverPose(loc, 0, hover);
  if (holding) {   // a cube in the hand: lower it over the sensor (else read what lies on the station)
    setPhase("descend", loc, 0);
    if ((e = move(hold, settings.speedFine(), true)) != "") return lost(e);
    delay(250);
  }
  setPhase("read", loc, 0);
  ColorReading rd = colorSensor.read(cfg::COLOR_SAMPLES);
  {
    StateLock l;
    robotState.lastColor = rd;
  }
  out["color"] = rd.name.isEmpty() ? nullptr : rd.name.c_str();   // null: no taught colour within tolerance
  if (rd.ok) {
    out["nearest"] = rd.nearest;
    out["distance"] = rd.distance;
    out["tolerance"] = rd.tolerance;
    out["certainty"] = rd.margin;
    JsonArray rgb = out["rgb"].to<JsonArray>();
    rgb.add(rd.nr);
    rgb.add(rd.ng);
    rgb.add(rd.nb);
  }
  if (holding) {
    setPhase("lift");
    e = move(hover, settings.speedFine(), true);
    if (!e.isEmpty()) setAt(-1, 0);
  }
  if (!rd.ok) return "colour sensor not responding";
  if (colorSensor.count() == 0) return "no colours taught yet (setup menu on the robot's screen)";
  return e;
}

// Setup menu only: go down to the grasp height where the robot is, and stay (to check the height by eye).
String rProbe(JsonVariantConst, JsonObject out) {
  int loc, level;
  String e = whereAmI(loc, level);
  if (!e.isEmpty()) return e;
  if (LOCATIONS[loc].kind == Kind::Home) return "nothing to check at home";
  Pose p;
  workspace.graspPose(loc, level, p);
  setPhase("descend", loc, level);
  e = move(p, settings.speedFine(), true);
  setAt(-1, 0);                     // no longer above: the next goTo lifts first
  putWhere(out, loc, level);
  return e;
}

// ------------------------------------------------------------------ instant actions
String rStop(JsonVariantConst, JsonObject out) {
  actions::stopAll("stopped");
  setAt(-1, 0);
  out["stopped"] = true;
  return "";
}

String rSetLed(JsonVariantConst in, JsonObject out) {
  StateLock l;
  if (strcmp(in["mode"] | "", "status") == 0) {
    robotState.ledAuto = true;
    out["mode"] = "status";
    return "";
  }
  robotState.ledAuto = false;
  robotState.led[0] = in["r"];
  robotState.led[1] = in["g"];
  robotState.led[2] = in["b"];
  cobot.setColor(robotState.led[0], robotState.led[1], robotState.led[2]);
  out["mode"] = "manual";
  return "";
}

// ------------------------------------------------------------------ schemas for the Thing Description
const char S_GOTO[] =
    "{\"type\":\"object\",\"properties\":{\"location\":{\"type\":\"string\",\"enum\":[\"bay1\",\"bay2\",\"bay3\","
    "\"bay4\",\"bay5\",\"bay6\",\"bay7\",\"bay8\",\"bay9\",\"T1\",\"T2\",\"T3\",\"station\",\"home\"]},\"level\":{"
    "\"type\":\"integer\",\"minimum\":0,\"maximum\":3,\"default\":0,\"description\":\"towers only: 0 = on the base, 1 = "
    "on one cube, ... 3\"}},\"required\":[\"location\"]}";
const char S_WHERE[] =
    "{\"type\":\"object\",\"properties\":{\"location\":{\"type\":\"string\"},\"level\":{\"type\":\"integer\"}}}";
const char S_COLOR[] =
    "{\"type\":\"object\",\"properties\":{\"color\":{\"type\":[\"string\",\"null\"],\"description\":\"the taught "
    "colour it matches (red, green, ...), null if none is within tolerance\"},\"nearest\":{\"type\":\"string\"},"
    "\"distance\":{\"type\":\"number\"},\"tolerance\":{\"type\":\"number\"},\"certainty\":{\"type\":\"number\",\"description\":\"how much closer than the second "
    "best colour (bigger = surer)\"},\"rgb\":{\"type\":\"array\",\"description\":\"r/c, g/c, b/c\"}}}";
const char S_LED[] =
    "{\"type\":\"object\",\"properties\":{\"r\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":255},\"g\":{\"type\":"
    "\"integer\",\"minimum\":0,\"maximum\":255},\"b\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":255},\"mode\":{"
    "\"type\":\"string\",\"enum\":[\"status\"],\"description\":\"status: the LED shows the robot's state again\"}}}";

}  // namespace

// name, title, description, motion, safe, validate, run, input schema, output schema
const ActionSpec ACTIONS[] = {
    {"goTo", "Go to a location",
     "Travel safely and stop above the location (above the given tower level). The hand stays as it is.", true, false,
     vGoTo, rGoTo, S_GOTO, S_WHERE},
    {"grab", "Grab a cube here",
     "Where the robot is (after goTo): open the hand, go down, close, come back up. Fails if the hand closed on nothing.",
     true, false, vNone, rGrab, nullptr, S_WHERE},
    {"release", "Release the cube here",
     "Where the robot is (after goTo): go down, open the hand, come back up. Fails if the hand is empty.", true, false,
     vNone, rRelease, nullptr, S_WHERE},
    {"readColor", "Read a colour",
     "At the station (after goTo station): hold the cube over the sensor, read it, come back up.", true, false, vNone,
     rReadColor, nullptr, S_COLOR},
    {"setLed", "Set the head LED", "Colour of the LED on the robot's head, or mode: status to show the robot's state.",
     false, true, vLed, rSetLed, S_LED, nullptr},
    {"stop", "Stop", "Stop the arm now.", false, true, vNone, rStop, nullptr, nullptr},
};
const int NUM_ACTIONS = sizeof(ACTIONS) / sizeof(ACTIONS[0]);

const ActionSpec SETUP_ACTIONS[] = {
    {"probe", "Check the grasp height", "", true, false, vNone, rProbe, nullptr, nullptr},
};
const int NUM_SETUP_ACTIONS = sizeof(SETUP_ACTIONS) / sizeof(SETUP_ACTIONS[0]);
