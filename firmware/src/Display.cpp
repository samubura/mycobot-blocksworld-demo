// The M5 screen, kept simple enough to read from a few metres:
//
//   +--------------------------------------+
//   | BUSY                     192.168.1.42|   coloured bar: state
//   |                                      |
//   |              GRABBING                |   what it does
//   |               BAY 3                  |   where (big)
//   |               level 2                |
//   |                                      |
//   |   STOP                       INFO    |   what the buttons do now
//   +--------------------------------------+
//
// When a colour has just been read, the middle shows it as a big patch with its name.
// The screen is only redrawn when what it shows changes.
#include "Display.h"
#include <M5Unified.h>
#include <WiFi.h>
#include "CobotLink.h"
#include "Setup.h"
#include "State.h"
#include "config.h"

namespace {
M5Canvas canvas(&M5.Display);
bool canvasOk = false;
bool infoPage = false;
String lastSignature;
constexpr uint32_t COLOR_SHOWN_MS = 20000;   // a read colour stays on screen this long

// Words on the screen, in one place.
const char* verbFor(const String& action, bool home) {
  if (action == "goTo") return home ? "GOING HOME" : "GOING TO";
  if (action == "grab") return "GRABBING";
  if (action == "release") return "RELEASING";
  if (action == "readColor") return "READING COLOUR";
  if (action == "probe") return "CHECKING HEIGHT";
  return "...";
}

// Short version of the API's error messages, for the audience.
String errorFor(const String& e) {
  struct { const char* starts; const char* says; } T[] = {
      {"nothing to grab", "NOTHING THERE"},       {"not holding", "HAND EMPTY"},
      {"not above any", "GO SOMEWHERE FIRST"},    {"already holding", "HAND FULL"},
      {"colour sensor", "NO COLOUR SENSOR"},      {"no colours taught", "NO COLOURS TAUGHT"},
      {"not calibrated", "NOT CALIBRATED"},       {"no answer from the robot", "ARM NOT ANSWERING"},
      {"goTo station", "NOT AT THE STATION"},     {"cannot", "NOT HERE"},
  };
  for (auto& t : T)
    if (e.startsWith(t.starts)) return t.says;
  return "CAN'T GET THERE";   // joint limit, unreachable, timeout, ...
}

uint16_t c565(uint32_t rgb) { return M5.Display.color565(rgb >> 16, (rgb >> 8) & 0xFF, rgb & 0xFF); }

bool lightColor(uint32_t rgb) {
  return ((rgb >> 16) * 3 + ((rgb >> 8) & 0xFF) * 6 + (rgb & 0xFF)) / 10 > 140;
}

struct Frame {               // everything one frame shows; also its signature
  uint32_t bar = 0;
  String state, ip, verb, big, sub, hintA, hintB, hintC;
  bool swatch = false;
  uint32_t rgb = 0;
  String signature() const {
    return state + "|" + ip + "|" + verb + "|" + big + "|" + sub + "|" + hintA + hintB + hintC + "|" + swatch + rgb;
  }
};

void colorPatch(Frame& f, const ColorReading& rd) {
  const cfg::ColorName* cn = cfg::findColorName(rd.name);
  f.swatch = true;
  if (cn) {
    f.rgb = cn->rgb;
    f.big = cn->label;
  } else {   // no taught colour: show what the sensor saw
    auto ch = [](float v) { return (uint32_t)constrain(v * 3.0f * 255.0f, 0.0f, 255.0f); };
    f.rgb = (ch(rd.nr) << 16) | (ch(rd.ng) << 8) | ch(rd.nb);
    f.big = "UNKNOWN";
  }
}

void buildMain(Frame& f) {
  StateLock l;
  const RobotState& s = robotState;
  f.ip = WiFi.isConnected() ? WiFi.localIP().toString() : String("no Wi-Fi");
  f.hintC = "INFO";
  switch (s.mode) {
    case Mode::Busy: {
      f.bar = 0x1E88E5;
      f.state = "BUSY";
      int loc = s.targetLoc;
      bool home = loc >= 0 && cfg::LOCATIONS[loc].kind == cfg::Kind::Home;
      f.verb = verbFor(s.action, home);
      if (loc >= 0 && !home) {
        f.big = cfg::LOCATIONS[loc].label;
        if (cfg::LOCATIONS[loc].kind == cfg::Kind::Tower) f.sub = String("level ") + s.targetLevel;
      }
      f.hintA = "STOP";
      f.hintC = "";
      break;
    }
    case Mode::Error:
      f.bar = 0xE53935;
      f.state = "ERROR";
      f.verb = "FAILED";
      f.big = errorFor(s.lastError);
      f.sub = s.lastError;   // the API's words, small
      f.hintB = "hold: SETUP";
      break;
    case Mode::Offline:
      f.bar = 0x616161;
      f.state = "OFFLINE";
      f.verb = "ARM NOT ANSWERING";
      f.sub = "is it powered? (12 V)";
      f.hintB = "hold: SETUP";
      break;
    default: {   // idle
      f.bar = 0x43A047;
      f.state = "READY";
      f.hintB = "hold: SETUP";
      if (s.lastColor.ok && millis() - s.lastColor.atMs < COLOR_SHOWN_MS) {
        f.verb = "COLOUR";
        colorPatch(f, s.lastColor);
      } else if (s.atLoc >= 0) {
        bool home = cfg::LOCATIONS[s.atLoc].kind == cfg::Kind::Home;
        f.verb = home ? "HOME" : "ABOVE";
        if (!home) f.big = cfg::LOCATIONS[s.atLoc].label;
        if (cfg::LOCATIONS[s.atLoc].kind == cfg::Kind::Tower) f.sub = String("level ") + s.atLevel;
      } else {
        f.verb = workspace.calibrated() ? "WAITING" : "NOT CALIBRATED";
        if (!workspace.calibrated()) f.sub = "hold B for setup";
      }
      if (s.holding && f.sub.isEmpty()) f.sub = "holding a cube";
    }
  }
}

void buildInfo(Frame& f) {
  f.bar = 0x424242;
  f.state = "INFO";
  f.ip = "";
  String ip = WiFi.isConnected() ? WiFi.localIP().toString() : String("no Wi-Fi");
  f.verb = "Thing Description";
  f.big = ip;
  f.sub = String("http://") + HOSTNAME_STR + ".local/td   " + (workspace.calibrated() ? "calibrated" : "not calibrated") +
          "   colours " + colorSensor.count() + (colorSensor.present() ? "" : "   NO SENSOR");
  f.hintC = "BACK";
}

void buildSetup(Frame& f) {
  setupMenu::View v = setupMenu::view();
  f.bar = 0xFB8C00;
  f.state = v.title;
  f.big = v.big;
  f.sub = v.sub;
  f.hintA = v.hintA;
  f.hintB = v.hintB;
  f.hintC = v.hintC;
  f.swatch = v.swatch;
  f.rgb = v.rgb;
}

// Biggest of the fonts that fits the width.
void fitFont(const String& t, int maxW) {
  static const lgfx::IFont* sizes[] = {&fonts::FreeSansBold24pt7b, &fonts::FreeSansBold18pt7b, &fonts::FreeSansBold12pt7b,
                                       &fonts::FreeSansBold9pt7b};
  for (auto* f : sizes) {
    canvas.setFont(f);
    if (canvas.textWidth(t) <= maxW) return;
  }
}

// One or two lines of small text, wrapped at spaces.
void smallText(const String& t, int y) {
  canvas.setFont(&fonts::FreeSans9pt7b);
  if (canvas.textWidth(t) <= 300) {
    canvas.drawString(t, 160, y);
    return;
  }
  int cut = t.length();
  while (cut > 0 && (t[cut - 1] != ' ' || canvas.textWidth(t.substring(0, cut - 1)) > 300)) cut--;
  if (cut <= 0) cut = t.length() / 2;
  canvas.drawString(t.substring(0, cut), 160, y - 10);
  canvas.drawString(t.substring(cut), 160, y + 10);
}

void draw(const Frame& f) {
  canvas.fillSprite(TFT_BLACK);
  // top bar
  canvas.fillRect(0, 0, 320, 34, c565(f.bar));
  canvas.setTextColor(lightColor(f.bar) ? TFT_BLACK : TFT_WHITE);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.drawString(f.state, 8, 17);
  canvas.setTextDatum(middle_right);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.drawString(f.ip, 314, 17);

  canvas.setTextDatum(middle_center);
  canvas.setTextColor(TFT_WHITE);
  if (f.verb.length()) {
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.drawString(f.verb, 160, 62);
  }
  if (f.swatch) {
    canvas.fillRoundRect(40, 84, 240, 76, 10, c565(f.rgb));
    canvas.drawRoundRect(40, 84, 240, 76, 10, TFT_DARKGREY);
    canvas.setTextColor(lightColor(f.rgb) ? TFT_BLACK : TFT_WHITE);
  }
  if (f.big.length()) {
    fitFont(f.big, f.swatch ? 220 : 304);
    canvas.drawString(f.big, 160, 122);
  }
  canvas.setTextColor(TFT_LIGHTGREY);
  if (f.sub.length()) smallText(f.sub, 182);

  // button hints, over A / B / C
  canvas.setFont(&fonts::FreeSansBold9pt7b);
  canvas.setTextDatum(bottom_center);
  canvas.setTextColor(f.hintA == "STOP" ? c565(0xEF5350) : TFT_WHITE);
  canvas.drawString(f.hintA, 65, 236);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(f.hintB, 160, 236);
  canvas.drawString(f.hintC, 255, 236);
  canvas.pushSprite(0, 0);
}
}  // namespace

namespace display {

void begin() {
  M5.Display.setRotation(1);
  canvas.setColorDepth(8);
  canvasOk = canvas.createSprite(320, 240) != nullptr;
  message("myCobot blocksworld", "connecting to Wi-Fi...");
}

void message(const String& line1, const String& line2) {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSansBold12pt7b);
  M5.Display.drawString(line1, 160, 105);
  M5.Display.setFont(&fonts::FreeSans9pt7b);
  M5.Display.drawString(line2, 160, 140);
  lastSignature = "";
}

void toggleInfo() { infoPage = !infoPage; }

void update() {
  if (!canvasOk) return;
  Frame f;
  Mode m;
  {
    StateLock l;
    m = robotState.mode;
  }
  if (m != Mode::Busy && setupMenu::active()) buildSetup(f);
  else if (infoPage && m != Mode::Busy) buildInfo(f);
  else buildMain(f);
  String sig = f.signature();
  if (sig == lastSignature) return;   // nothing changed: leave the screen alone
  lastSignature = sig;
  draw(f);
}

}  // namespace display
