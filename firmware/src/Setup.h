// The setup menu on the robot's own screen and buttons: teaching positions and colours, speed, checks.
// Nothing of this is reachable over the network.
#pragma once
#include <Arduino.h>

namespace setupMenu {

struct View {
  String title;           // small, in the top bar
  String big;             // the main line
  String sub;             // one line under it
  String hintA, hintB, hintC;   // labels over the three buttons
  bool swatch = false;    // show a colour patch behind `big`
  uint32_t rgb = 0;
};

bool active();            // the menu is open (also during a test move started from it)
bool canEnter();          // idle, nothing running
void enter();
void handleButtons();     // call from loop() while the robot is in setup mode
void tick();              // call from loop(): finishes readings and test moves
View view();

}  // namespace setupMenu
