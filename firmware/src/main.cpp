// myCobot 280 (M5) blocksworld firmware: the robot as a W3C Web of Thing.
//
// Runs on the M5Stack Basic in the robot's base, in place of Elephant's Transponder.
//   core 1, "motion" task : runs the one motion action accepted at a time (Actions.cpp, Skills.cpp)
//   async TCP task        : HTTP / Thing Description / SSE (Thing.cpp)
//   loop()                : buttons and setup menu, answering finished requests, pose polling, LED, screen
#include <ESPmDNS.h>
#include <M5Unified.h>
#include <WiFi.h>
#include "Actions.h"
#include "CobotLink.h"
#include "ColorSensor.h"
#include "Display.h"
#include "Setup.h"
#include "State.h"
#include "Thing.h"
#include "Workspace.h"
#include "config.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy include/secrets.h.example to include/secrets.h and put your Wi-Fi name and password in it."
#endif
#ifndef THING_HOSTNAME
#define THING_HOSTNAME "mycobot"
#endif

const char* HOSTNAME_STR = THING_HOSTNAME;

namespace {

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(THING_HOSTNAME);
  WiFi.setSleep(false);                 // lower, steadier latency for the HTTP API
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(250);
    M5.update();
  }
  if (WiFi.isConnected()) {
    Serial.printf("Wi-Fi: %s  ->  http://%s/.well-known/wot\n", WiFi.localIP().toString().c_str(),
                  WiFi.localIP().toString().c_str());
  } else {
    Serial.println("Wi-Fi: not connected yet, will keep trying");
  }
  if (MDNS.begin(THING_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("wot", "tcp", 80);                   // WoT discovery (DNS-SD)
    MDNS.addServiceTxt("wot", "tcp", "td", "/.well-known/wot");
    MDNS.addServiceTxt("wot", "tcp", "type", "Thing");
  }
}

// Status colours for the Atom LED when the agent has not taken it over.
void ledFromState() {
  static int last = -1;
  uint8_t r = 0, g = 0, b = 0;
  bool autoMode;
  Mode m;
  {
    StateLock l;
    autoMode = robotState.ledAuto;
    m = robotState.mode;
  }
  if (!autoMode) {
    last = -1;
    return;
  }
  switch (m) {
    case Mode::Idle: g = 60; break;
    case Mode::Busy: b = 120; break;
    case Mode::Error: r = 150; break;
    case Mode::Setup: r = 150; g = 70; break;
    default: return;
  }
  int code = (r << 16) | (g << 8) | b;
  if (code == last) return;
  if (cobot.setColor(r, g, b)) last = code;
  StateLock l;
  robotState.led[0] = r;
  robotState.led[1] = g;
  robotState.led[2] = b;
}

// While nothing runs, keep pose and gripper fresh (the motion task does it while moving).
void pollRobot() {
  static uint32_t lastPose = 0, lastGrip = 0;
  Mode m;
  {
    StateLock l;
    m = robotState.mode;
  }
  if (m == Mode::Busy) return;
  uint32_t now = millis();
  uint32_t period = m == Mode::Setup ? 200 : 600;   // faster while someone may move the arm by hand
  if (now - lastPose >= period) {
    lastPose = now;
    float c[6], a[6];
    bool okC = cobot.getCoords(c);
    bool okA = cobot.getAngles(a);
    StateLock l;
    if (okC) {
      for (int k = 0; k < 6; k++) robotState.pose[k] = c[k];
      robotState.poseValid = true;
    }
    if (okA)
      for (int k = 0; k < 6; k++) robotState.angles[k] = a[k];
    bool alive = cobot.connected();
    if (!alive && robotState.mode == Mode::Idle) robotState.mode = Mode::Offline;
    if (alive && robotState.mode == Mode::Offline) robotState.mode = Mode::Idle;
  }
  if (now - lastGrip >= 2000 && m != Mode::Offline) {
    lastGrip = now;
    int g = cobot.getGripperValue();
    StateLock l;
    robotState.gripper = g;
  }
}

void handleButtons() {
  if (setupMenu::active()) return setupMenu::handleButtons();     // the menu owns the buttons (A = STOP while it moves)
  if (M5.BtnA.wasPressed()) {                              // A: STOP, always
    JsonDocument none;
    String err;
    actions::submit(*findSpec("stop", false), none.as<JsonVariantConst>(), err, true);
  }
  if (M5.BtnB.wasHold() && setupMenu::canEnter()) setupMenu::enter();   // hold B: setup menu
  if (M5.BtnC.wasClicked()) display::toggleInfo();        // C: info page
}

}  // namespace

void setup() {
  auto mc = M5.config();
  mc.serial_baudrate = 115200;
  mc.internal_imu = false;
  mc.internal_spk = false;                // the speaker shares a pin some users wire to; we don't need it
  M5.begin(mc);
  M5.BtnB.setHoldThresh(1500);

  initState();
  display::begin();
  settings.load();
  workspace.load();
  settings.apply();

  cobot.begin(Serial2, cfg::ATOM_RX, cfg::ATOM_TX, cfg::ATOM_BAUD);
  delay(300);
  cobot.powerOn();

  bool sensor = colorSensor.begin();
  {
    StateLock l;
    robotState.sensorPresent = sensor;
    robotState.mode = Mode::Offline;          // becomes idle at the first answer from the Atom
  }
  Serial.printf("colour sensor: %s\n", sensor ? "found" : "NOT found (Grove port A?)");

  connectWifi();
  thing::begin();
  actions::begin();
  ledFromState();
}

void loop() {
  M5.update();
  handleButtons();
  setupMenu::tick();
  actions::serviceWaiters();
  pollRobot();
  static uint32_t lastLed = 0, lastFrame = 0;
  uint32_t now = millis();
  if (now - lastLed > 300) {
    lastLed = now;
    ledFromState();
  }
  if (now - lastFrame > 200) {
    lastFrame = now;
    display::update();
  }
  delay(5);
}
