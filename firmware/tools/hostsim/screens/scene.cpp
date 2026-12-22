#include "Display.h"
#include "Setup.h"
#include "State.h"
#include "config.h"
#include <M5Unified.h>
#include <cstdio>
const char* HOSTNAME_STR = "mycobot";
extern FILE* gfxLog;
void frame(const char* name) {
  char p[128]; snprintf(p, 128, "%s/%s.log", getenv("OUT") ? getenv("OUT") : "/tmp", name);
  gfxLog = fopen(p, "w"); display::update(); fclose(gfxLog); gfxLog = nullptr;
}
void set(std::function<void(RobotState&)> f) { StateLock l; f(robotState); }
int main() {
  initState();
  display::begin();
  set([](RobotState& s) { s.mode = Mode::Busy; s.action = "grab"; s.targetLoc = cfg::findLocation("bay3"); });
  frame("1_busy_grab");
  set([](RobotState& s) { s.action = "goTo"; s.targetLoc = cfg::findLocation("T2"); s.targetLevel = 2; });
  frame("2_busy_goto_tower");
  set([](RobotState& s) { s.mode = Mode::Idle; s.action = ""; s.lastColor.ok = true; s.lastColor.name = "red"; s.lastColor.atMs = millis(); s.holding = true; });
  frame("3_idle_color");
  set([](RobotState& s) { s.lastColor.ok = false; s.atLoc = cfg::findLocation("T1"); s.atLevel = 1; s.holding = true; });
  delay(30); frame("4_idle_at");   // (atMs 0 = long ago only after 20 s on a real clock; force below)
  set([](RobotState& s) { s.mode = Mode::Error; s.lastError = "nothing to grab at bay2"; });
  frame("5_error");
  set([](RobotState& s) { s.mode = Mode::Idle; s.lastError = ""; });
  setupMenu::enter(); frame("6_setup_menu");
  M5.BtnC.pressed = true; setupMenu::handleButtons(); M5.BtnC.pressed = true; setupMenu::handleButtons();
  M5.BtnB.clicked = true; setupMenu::handleButtons(); frame("7_setup_color");
  M5.BtnB.clicked = true; setupMenu::handleButtons(); frame("8_setup_color_place");
}
