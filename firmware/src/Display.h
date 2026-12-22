#pragma once
#include <Arduino.h>

extern const char* HOSTNAME_STR;

namespace display {
void begin();                                       // splash screen, allocates the frame buffer
void message(const String& line1, const String& line2);
void update();                                      // draws one frame (call ~5 times a second)
void toggleInfo();                                  // map <-> info page (button C)
}
