#include "State.h"
#include <Preferences.h>

RobotState robotState;
Settings settings;
SemaphoreHandle_t stateMutex = nullptr;

void initState() {
  if (!stateMutex) stateMutex = xSemaphoreCreateRecursiveMutex();
}

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Idle: return "idle";
    case Mode::Busy: return "busy";
    case Mode::Error: return "error";
    case Mode::Setup: return "setup";
    default: return "offline";
  }
}

void Settings::toJson(JsonObject o) const {
  o["speed"] = speed;
  o["yawFollow"] = yawFollow;
  o["transitHeight"] = transitHeight;
  o["gripperEmptyBelow"] = gripperEmptyBelow;
  o["gripperSpeed"] = gripperSpeed;
}

void Settings::fromJson(JsonObjectConst o) {
  speed = constrain(o["speed"] | speed, 0, (int)(sizeof(cfg::SPEEDS) / sizeof(cfg::SPEEDS[0])) - 1);
  yawFollow = constrain(o["yawFollow"] | yawFollow, -1, 1);
  transitHeight = constrain(o["transitHeight"] | transitHeight, 110.0f, 200.0f);
  gripperEmptyBelow = constrain(o["gripperEmptyBelow"] | gripperEmptyBelow, 0, 100);
  gripperSpeed = constrain(o["gripperSpeed"] | gripperSpeed, 1, 100);
}

void Settings::apply() const {
  workspace.setTransitHeight(transitHeight);
  workspace.setYawSign(yawFollow);
}

void Settings::load() {
  Preferences p;
  p.begin("bw-set", true);
  String s = p.getString("set", "{}");
  p.end();
  JsonDocument d;
  if (!deserializeJson(d, s)) fromJson(d.as<JsonObjectConst>());
}

void Settings::save() const {
  JsonDocument d;
  toJson(d.to<JsonObject>());
  String s;
  serializeJson(d, s);
  Preferences p;
  p.begin("bw-set", false);
  p.putString("set", s);
  p.end();
}
