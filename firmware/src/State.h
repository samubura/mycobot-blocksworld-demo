// Shared robot state: written by the motion task and the setup menu, read by the web server and the screen.
// It is the robot's own state only (where it is, what its hand does). What is where in the world is the agent's.
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "ColorSensor.h"
#include "Workspace.h"

// Kept in flash, changed from the setup menu.
struct Settings {
  int speed = 1;          // index into cfg::SPEEDS
  int yawFollow = 1;      // gripper turns with each pocket: 1, -1 if it turns the wrong way, 0 = never turns
  float transitHeight = cfg::TRANSIT_Z;
  int gripperEmptyBelow = cfg::GRIPPER_EMPTY_BELOW;
  int gripperSpeed = cfg::GRIPPER_SPEED;

  int speedTravel() const { return cfg::SPEEDS[speed].travel; }
  int speedApproach() const { return cfg::SPEEDS[speed].approach; }
  int speedFine() const { return cfg::SPEEDS[speed].fine; }
  void toJson(JsonObject o) const;
  void fromJson(JsonObjectConst o);
  void load();
  void save() const;
  void apply() const;     // passes yaw and travel height on to the workspace
};

enum class Mode : uint8_t { Idle, Busy, Error, Setup, Offline };

struct RobotState {
  Mode mode = Mode::Offline;
  String action;          // running action ("" when idle)
  uint32_t actionId = 0;
  String phase;           // "travel", "descend", "grip", "lift", "read", ...
  int targetLoc = -1;     // where the running action goes
  int targetLevel = 0;
  int atLoc = -1;         // where the robot is: above this location (-1 = not above any)
  int atLevel = 0;
  bool holding = false;   // a cube is in the hand
  String lastError;
  Pose pose;
  float angles[6] = {0};
  bool poseValid = false;
  int gripper = -1;
  ColorReading lastColor;
  bool ledAuto = true;
  uint8_t led[3] = {0, 0, 0};
  bool sensorPresent = false;
};

extern RobotState robotState;
extern Settings settings;
extern SemaphoreHandle_t stateMutex;

struct StateLock {
  StateLock() { xSemaphoreTakeRecursive(stateMutex, portMAX_DELAY); }
  ~StateLock() { xSemaphoreGiveRecursive(stateMutex); }
};

const char* modeName(Mode m);
void initState();
