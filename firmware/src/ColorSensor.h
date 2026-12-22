// M5Stack Unit Color (TCS3472) on Port A (I2C 0x29), plus named colour references.
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <vector>

struct ColorReading {
  bool ok = false;
  uint16_t r = 0, g = 0, b = 0, c = 0;   // raw counts
  float nr = 0, ng = 0, nb = 0;          // r/c, g/c, b/c (brightness-independent)
  String name;                            // the taught colour it matches ("" = none within its tolerance)
  String nearest;                         // the closest taught colour, even when out of tolerance
  float distance = -1;                    // distance to `nearest` (smaller = closer)
  float tolerance = -1;                   // how far `nearest` accepts a reading
  float margin = -1;                      // distance to the 2nd closest colour minus to the closest (bigger = surer)
  uint32_t atMs = 0;
  void toJson(JsonObject o) const;
};

class ColorSensor {
 public:
  bool begin();
  bool present() const { return _ok; }
  ColorReading read(int samples);                 // averages `samples` readings and classifies
  // Adds a sample to the colour (up to COLOR_MAX_SAMPLES, the oldest goes). Teach each colour a few
  // times (other faces, slightly different light): the spread of its samples widens its tolerance.
  int teach(const String& name, const ColorReading& r);   // returns the colour's sample count, 0 on failure
  bool forget(const String& name);
  void clear();
  int count() const { return (int)_refs.size(); }
  int samplesOf(const String& name) const;
  bool knows(const String& name) const;
  void referencesToJson(JsonObject o) const;
  void load();
  void save() const;

 private:
  bool readRaw(uint16_t& r, uint16_t& g, uint16_t& b, uint16_t& c);
  void classify(ColorReading& rd) const;
  bool _ok = false;
  struct Sample { float nr, ng, nb, lc; };
  struct Ref {
    String name;
    std::vector<Sample> samples;
    float tolerance() const;
  };
  static float dist(const Sample& a, const Sample& b);
  std::vector<Ref> _refs;
};

extern ColorSensor colorSensor;
