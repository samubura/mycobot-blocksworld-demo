// Fixed facts about the robot and the printed cube ring.
// All ring geometry comes from cube_bank_v2.py (positions.json); keep them in sync.
#pragma once
#include <Arduino.h>

namespace cfg {

// ---------------------------------------------------------------- hardware
constexpr int ATOM_RX = 16;            // M5 Basic Serial2 <-> Atom (same as Elephant's Transponder)
constexpr int ATOM_TX = 17;
constexpr uint32_t ATOM_BAUD = 1000000;

// ---------------------------------------------------------------- ring geometry
// "Ring frame": robot axis at (0,0), table at z = 0, mm. +y toward the table edge
// (yellow front plate), -y toward the ring. Seen from the audience behind the ring,
// towers are on the left (x < 0) and the bays on the right (x > 0).
// Heights are FINGERTIP heights above the table.
// Teaching: the open gripper rests on the plate around a pocket (fingertips on the plate's top surface).
constexpr float CUBE = 30.0f;
constexpr float POCKET_FLOOR_Z = 3.5f;          // cube bottom in a pocket
constexpr float PLATE_TOP_Z = 8.0f;             // plate surface around the pockets (floor + 4.5 deep)
constexpr float TEACH_TOUCH_Z = PLATE_TOP_Z;    // fingertip height in a taught pose
constexpr float LEVEL_HEIGHT = 30.0f;           // one cube
constexpr float GRASP_ABOVE_BOTTOM = 6.5f;      // fingertips above the cube's bottom face when gripping
                                                // (level 0: 2 mm above the plate, clear of the pocket rim)
constexpr float STATION_HOLD_BOTTOM_Z = 21.5f;  // cube bottom when held over the colour sensor
constexpr float PLACE_RELEASE_GAP = 1.0f;       // release this much above the resting height
constexpr float HOVER_CLEARANCE = 45.0f;        // hover = grasp + this
constexpr float TRANSIT_RADIUS = 185.0f;        // travel ring between locations
constexpr float TRANSIT_Z = 160.0f;             // fingertips while travelling: a held cube clears 4-cube towers
constexpr int MAX_TOWER_LEVEL = 3;              // tower levels 0..3 = up to 4 cubes
constexpr float MIN_TABLE_Z = PLATE_TOP_Z + 1;  // never send the fingertips lower than this

enum class Kind : uint8_t { Bay, Tower, Station, Home };

struct Location {
  const char* name;   // what the API uses
  Kind kind;
  float x, y;         // ring frame, mm (cube centre)
  const char* label;  // what the screen shows
};

// Ring positions from positions.json. "home" is the parking point on the travel ring, toward the audience.
constexpr Location LOCATIONS[] = {
    {"bay1", Kind::Bay, 57.9f, -156.7f, "BAY 1"},
    {"bay2", Kind::Bay, 91.2f, -205.7f, "BAY 2"},
    {"bay3", Kind::Bay, 141.4f, -175.0f, "BAY 3"},
    {"bay4", Kind::Bay, 108.5f, -127.0f, "BAY 4"},
    {"bay5", Kind::Bay, 181.9f, -132.4f, "BAY 5"},
    {"bay6", Kind::Bay, 145.7f, -81.6f, "BAY 6"},
    {"bay7", Kind::Bay, 210.0f, -80.7f, "BAY 7"},
    {"bay8", Kind::Bay, 164.9f, -26.1f, "BAY 8"},
    {"bay9", Kind::Bay, 223.8f, -23.5f, "BAY 9"},
    {"T1", Kind::Tower, -105.8f, -145.6f, "T1"},
    {"T2", Kind::Tower, -154.3f, -92.7f, "T2"},
    {"T3", Kind::Tower, -178.2f, -25.1f, "T3"},
    {"station", Kind::Station, -28.7f, -162.5f, "STATION"},
    {"home", Kind::Home, 0.0f, -185.0f, "HOME"},
};
constexpr int NUM_LOCATIONS = sizeof(LOCATIONS) / sizeof(LOCATIONS[0]);

inline int findLocation(const char* name) {
  if (!name) return -1;
  for (int i = 0; i < NUM_LOCATIONS; i++)
    if (strcasecmp(LOCATIONS[i].name, name) == 0) return i;
  return -1;
}

// A cube can be taken from / left on a bay or a tower.
inline bool holdsCubes(Kind k) { return k == Kind::Bay || k == Kind::Tower; }

inline int maxLevel(Kind k) { return k == Kind::Tower ? MAX_TOWER_LEVEL : 0; }

// Height (ring frame, table z) of the grasp point for a cube at `level` in a location.
// (Home has no grasp height: it is only a parking point at travel height.)
inline float graspZ(Kind k, int level) {
  if (k == Kind::Station) return STATION_HOLD_BOTTOM_Z + GRASP_ABOVE_BOTTOM;
  if (k == Kind::Home) return TRANSIT_Z - HOVER_CLEARANCE;
  return POCKET_FLOOR_Z + LEVEL_HEIGHT * level + GRASP_ABOVE_BOTTOM;
}

// ---------------------------------------------------------------- motion
// Speeds 1..100 for: travel around the ring, approach, last centimetres. Chosen in the setup menu.
struct SpeedPreset { const char* label; int travel, approach, fine; };
constexpr SpeedPreset SPEEDS[] = {{"SLOW", 30, 20, 10}, {"NORMAL", 60, 35, 20}, {"FAST", 80, 50, 25}};
constexpr int GRIPPER_SPEED = 60;
constexpr int GRIPPER_EMPTY_BELOW = 8;   // gripper value after closing below this = nothing in the hand
constexpr uint32_t MOVE_TIMEOUT_MS = 20000;
constexpr float ARRIVE_TOLERANCE_MM = 3.0f;

// ---------------------------------------------------------------- colour sensor
constexpr uint8_t TCS_ADDR = 0x29;
constexpr int COLOR_SAMPLES = 4;              // readings averaged per read (~110 ms each)
// Colour matching (distances in normalised r/c, g/c, b/c units; see ColorSensor.cpp).
// First guesses: check them with real cubes (readColor returns distance and tolerance) and adjust.
constexpr float COLOR_BRIGHTNESS_WEIGHT = 0.15f;  // weight of log-brightness difference
constexpr float COLOR_TOLERANCE_MIN = 0.06f;      // a colour accepts readings at least this close
constexpr float COLOR_TOLERANCE_SPREAD = 1.5f;    // ...or 1.5x the spread of its own samples, if wider
constexpr int COLOR_MAX_SAMPLES = 6;              // samples kept per colour

// The colours that can be taught (setup menu). The API uses `name`; the screen shows `label`.
struct ColorName { const char* name; const char* label; uint32_t rgb; };
constexpr ColorName COLOR_NAMES[] = {
    {"red", "RED", 0xE53935},       {"green", "GREEN", 0x43A047},   {"blue", "BLUE", 0x1E88E5},
    {"yellow", "YELLOW", 0xFDD835}, {"orange", "ORANGE", 0xFB8C00}, {"purple", "PURPLE", 0x8E24AA},
    {"pink", "PINK", 0xEC407A},     {"cyan", "CYAN", 0x00ACC1},     {"white", "WHITE", 0xF5F5F5},
    {"black", "BLACK", 0x303030},   {"brown", "BROWN", 0x6D4C41},   {"grey", "GREY", 0x9E9E9E},
};
constexpr int NUM_COLOR_NAMES = sizeof(COLOR_NAMES) / sizeof(COLOR_NAMES[0]);
inline const ColorName* findColorName(const String& n) {
  for (const auto& c : COLOR_NAMES)
    if (n.equalsIgnoreCase(c.name)) return &c;
  return nullptr;
}

}  // namespace cfg
