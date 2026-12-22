#include "Setup.h"
#include <M5Unified.h>
#include "Actions.h"
#include "CobotLink.h"
#include "ColorSensor.h"
#include "State.h"
#include "Workspace.h"
#include "config.h"

namespace setupMenu {
namespace {

enum class S { Menu, TeachPick, TeachLimp, TestPick, Moving, TestAt, ProbeAt, ColorPick, ColorPlace, ColorReading,
               Gripper, Confirm, Message };

const char* MENU[] = {"TEACH POSITION", "TEST POSITION", "TEACH COLOUR",  "GRIPPER TEST", "SPEED",
                      "GRIPPER TURN",   "CLEAR POSITIONS", "CLEAR COLOURS", "EXIT"};
constexpr int MENU_N = sizeof(MENU) / sizeof(MENU[0]);
enum { M_TEACH, M_TEST, M_COLOR, M_GRIPPER, M_SPEED, M_YAW, M_CLEAR_CAL, M_CLEAR_COL, M_EXIT };

bool isActive = false;
S state = S::Menu;
int menu = 0;
int teachLoc = 4;        // bay5 by default: far from the robot's zero, good for the fit
int testLoc = 0;
int colorIdx = 0;
int confirmWhat = 0;
String message, messageSub;
S afterMoving = S::TestAt;
JobPtr job;
uint32_t readAt = 0;
ColorReading lastRead;
bool gripClosed = false;
int gripValue = -1;
uint32_t gripReadAt = 0;

const int NUM_TEACHABLE = 12;   // bays and towers come first in cfg::LOCATIONS

int wrap(int v, int n) { return (v % n + n) % n; }

void setMode(Mode m) {
  StateLock l;
  robotState.mode = m;
}

void show(const String& big, const String& sub) {
  message = big;
  messageSub = sub;
  state = S::Message;
}

void startMove(const char* action, int loc, S next) {
  JsonDocument in;
  if (loc >= 0) in["location"] = cfg::LOCATIONS[loc].name;
  String err;
  const ActionSpec* spec = findSpec(action, true);
  job = actions::submit(*spec, in.as<JsonVariantConst>(), err, true);
  if (!job) return show("CAN'T", err);
  afterMoving = next;
  state = S::Moving;
}

const char* yawLabel(int y) { return y > 0 ? "FOLLOWS THE BAY" : y < 0 ? "REVERSED" : "FIXED"; }

void gripper(bool close) {
  gripClosed = close;
  if (close) cobot.gripperClose(settings.gripperSpeed);
  else cobot.gripperOpen(settings.gripperSpeed);
  gripReadAt = millis() + 1000;   // read where it stopped once it has moved
  gripValue = -1;
}

void select() {
  switch (menu) {
    case M_TEACH: state = S::TeachPick; break;
    case M_TEST: state = S::TestPick; break;
    case M_COLOR: state = S::ColorPick; break;
    case M_GRIPPER:
      state = S::Gripper;
      gripper(false);
      break;
    case M_SPEED:
      settings.speed = wrap(settings.speed + 1, sizeof(cfg::SPEEDS) / sizeof(cfg::SPEEDS[0]));
      settings.save();
      break;
    case M_YAW:
      settings.yawFollow = settings.yawFollow > 0 ? -1 : settings.yawFollow < 0 ? 0 : 1;
      settings.save();
      settings.apply();
      break;
    case M_CLEAR_CAL:
    case M_CLEAR_COL:
      confirmWhat = menu;
      state = S::Confirm;
      break;
    case M_EXIT:
      cobot.powerOn();
      setMode(Mode::Idle);
      isActive = false;
      break;
  }
}

}  // namespace

bool active() { return isActive; }

bool canEnter() {
  StateLock l;
  return robotState.mode != Mode::Busy && robotState.mode != Mode::Setup && !actions::busy();
}

void enter() {
  state = S::Menu;
  menu = 0;
  isActive = true;
  setMode(Mode::Setup);
}

void handleButtons() {
  bool a = M5.BtnA.wasPressed(), b = M5.BtnB.wasClicked(), hold = M5.BtnB.wasHold(), c = M5.BtnC.wasPressed();
  switch (state) {
    case S::Menu:
      if (a) menu = wrap(menu - 1, MENU_N);
      if (c) menu = wrap(menu + 1, MENU_N);
      if (b) select();
      if (hold) { menu = M_EXIT; select(); }
      break;

    case S::TeachPick:
      if (a) teachLoc = wrap(teachLoc - 1, NUM_TEACHABLE);
      if (c) teachLoc = wrap(teachLoc + 1, NUM_TEACHABLE);
      if (hold) state = S::Menu;
      if (b) {
        cobot.gripperOpen(settings.gripperSpeed);
        delay(600);
        cobot.releaseServos();
        state = S::TeachLimp;
      }
      break;

    case S::TeachLimp:
      if (hold) {
        cobot.powerOn();
        state = S::Menu;
      }
      if (b) {
        Pose p;
        bool ok = false;
        for (int i = 0; i < 3 && !ok; i++) ok = cobot.getCoords(p.v);
        cobot.powerOn();
        if (!ok) return show("ARM NOT ANSWERING", "try again");
        workspace.teachReference(teachLoc, p);
        JsonDocument cal;
        workspace.toJson(cal.to<JsonObject>());
        int n = cal["references"] | 0;
        show("SAVED", n > 1 ? String("fit error ") + String(cal["residualMm"] | 0.0f, 1) + " mm over " + n + " positions"
                            : String("all positions computed from it"));
      }
      break;

    case S::TestPick:
      if (a) testLoc = wrap(testLoc - 1, cfg::NUM_LOCATIONS);
      if (c) testLoc = wrap(testLoc + 1, cfg::NUM_LOCATIONS);
      if (hold) state = S::Menu;
      if (b) {
        if (!workspace.calibrated()) return show("NOT CALIBRATED", "teach a position first");
        startMove("goTo", testLoc, S::TestAt);
      }
      break;

    case S::Moving:
      if (a) actions::stopAll("stopped");
      break;

    case S::TestAt:
      if (c || hold) state = S::TestPick;
      if (b && cfg::LOCATIONS[testLoc].kind != cfg::Kind::Home) startMove("probe", -1, S::ProbeAt);
      break;

    case S::ProbeAt:
      if (b || hold) startMove("goTo", testLoc, S::TestAt);   // back up
      break;

    case S::ColorPick:
      if (a) colorIdx = wrap(colorIdx - 1, cfg::NUM_COLOR_NAMES);
      if (c) colorIdx = wrap(colorIdx + 1, cfg::NUM_COLOR_NAMES);
      if (hold) state = S::Menu;
      if (b) state = S::ColorPlace;
      break;

    case S::ColorPlace:
      if (hold || (c && colorSensor.samplesOf(cfg::COLOR_NAMES[colorIdx].name))) state = S::ColorPick;
      if (b) {
        state = S::ColorReading;
        readAt = millis() + 300;   // let the screen show "reading" first
      }
      break;

    case S::Gripper:
      if (b) gripper(!gripClosed);
      if (hold || c) {
        gripper(false);
        state = S::Menu;
      }
      break;

    case S::Confirm:
      if (c || hold) state = S::Menu;
      if (b) {
        if (confirmWhat == M_CLEAR_CAL) {
          workspace.clear();
          show("POSITIONS CLEARED", "teach one to calibrate again");
        } else {
          colorSensor.clear();
          show("COLOURS CLEARED", "");
        }
      }
      break;

    case S::Message:
      if (b || hold) state = S::Menu;
      break;

    case S::ColorReading:
      break;
  }
}

void tick() {
  if (state == S::Moving && job && job->finished()) {
    if (job->status == "completed") state = afterMoving;
    else show(job->status == "cancelled" ? "STOPPED" : "CAN'T GET THERE", job->error);
    job.reset();
  }
  if (state == S::ColorReading && millis() >= readAt) {
    lastRead = colorSensor.read(cfg::COLOR_SAMPLES * 2);
    if (!lastRead.ok) return show("NO COLOUR SENSOR", "Grove port A, on the left");
    colorSensor.teach(cfg::COLOR_NAMES[colorIdx].name, lastRead);
    {
      StateLock l;
      robotState.lastColor = lastRead;
    }
    state = S::ColorPlace;   // ready for another sample of the same colour
  }
  if (state == S::Gripper && gripReadAt && millis() >= gripReadAt) {
    gripReadAt = 0;
    gripValue = cobot.getGripperValue();
  }
}

View view() {
  View v;
  v.title = "SETUP";
  v.hintA = "<";
  v.hintB = "OK";
  v.hintC = ">";
  const auto& teach = cfg::LOCATIONS[teachLoc];
  const auto& test = cfg::LOCATIONS[testLoc];
  const auto& col = cfg::COLOR_NAMES[colorIdx];
  switch (state) {
    case S::Menu:
      v.title = String("SETUP ") + (menu + 1) + "/" + MENU_N;
      v.big = MENU[menu];
      if (menu == M_SPEED) v.sub = cfg::SPEEDS[settings.speed].label;
      else if (menu == M_YAW) v.sub = yawLabel(settings.yawFollow);
      else if (menu == M_TEACH) v.sub = workspace.calibrated() ? "calibrated" : "not calibrated";
      else if (menu == M_COLOR) v.sub = String(colorSensor.count()) + " colours taught";
      else if (menu == M_GRIPPER) v.sub = "does it feel an empty grab?";
      else if (menu == M_EXIT) v.sub = "or hold B";
      break;
    case S::TeachPick:
      v.title = "TEACH POSITION";
      v.big = teach.label;
      v.sub = "choose, then OK";
      break;
    case S::TeachLimp:
      v.title = String("TEACH ") + teach.label;
      v.big = "HOLD THE ARM";
      v.sub = "open gripper resting on the plate, square to the pocket";
      v.hintA = "";
      v.hintB = "SAVE";
      v.hintC = "";
      break;
    case S::TestPick:
      v.title = "TEST POSITION";
      v.big = test.label;
      v.sub = "OK: goes above it";
      break;
    case S::Moving:
      v.big = "...";
      v.hintA = "STOP";
      v.hintB = v.hintC = "";
      break;
    case S::TestAt:
      v.title = "TEST POSITION";
      v.big = String("ABOVE ") + test.label;
      v.sub = test.kind == cfg::Kind::Home ? "" : "OK: goes down to grab height";
      v.hintA = "";
      v.hintB = test.kind == cfg::Kind::Home ? "" : "DOWN";
      v.hintC = "BACK";
      break;
    case S::ProbeAt:
      v.title = "TEST POSITION";
      v.big = test.label;
      v.sub = "fingertips just above the plate?";
      v.hintA = v.hintC = "";
      v.hintB = "UP";
      break;
    case S::ColorPick:
      v.title = "TEACH COLOUR";
      v.big = col.label;
      v.swatch = true;
      v.rgb = col.rgb;
      v.sub = colorSensor.knows(col.name) ? String(colorSensor.samplesOf(col.name)) + " samples: OK adds more" : "";
      break;
    case S::ColorPlace:
      v.title = String("TEACH ") + col.label;
      v.big = "ON THE STATION";
      v.sub = colorSensor.samplesOf(col.name) == 0
                  ? String("put the ") + col.label + " cube on it, then READ"
                  : String(colorSensor.samplesOf(col.name)) + " samples; turn the cube, READ again";
      v.hintA = "";
      v.hintB = "READ";
      v.hintC = colorSensor.samplesOf(col.name) ? "DONE" : "";
      break;
    case S::ColorReading:
      v.big = "READING...";
      v.hintA = v.hintB = v.hintC = "";
      break;
    case S::Gripper:
      v.title = "GRIPPER TEST";
      v.big = gripValue < 0 ? String("...") : String(gripValue);
      v.sub = gripClosed ? String("closed; counts as empty below ") + settings.gripperEmptyBelow : String("open");
      v.hintA = "";
      v.hintB = gripClosed ? "OPEN" : "CLOSE";
      v.hintC = "BACK";
      break;
    case S::Confirm:
      v.big = "SURE?";
      v.sub = confirmWhat == M_CLEAR_CAL ? "forget every taught position" : "forget every colour";
      v.hintA = "";
      v.hintB = "YES";
      v.hintC = "NO";
      break;
    case S::Message:
      v.big = message;
      v.sub = messageSub;
      v.hintA = v.hintC = "";
      v.hintB = "OK";
      break;
  }
  return v;
}

}  // namespace setupMenu
