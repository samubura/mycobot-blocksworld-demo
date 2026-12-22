#include "ColorSensor.h"
#include <M5Unified.h>
#include <Preferences.h>
#include "config.h"

ColorSensor colorSensor;

namespace {
constexpr uint8_t CMD = 0x80, AUTO_INC = 0x20;
constexpr uint8_t REG_ENABLE = 0x00, REG_ATIME = 0x01, REG_CONTROL = 0x0F, REG_ID = 0x12, REG_STATUS = 0x13,
                  REG_CDATAL = 0x14;
constexpr uint32_t I2C_FREQ = 400000;
constexpr uint8_t ATIME_100MS = 0xD6;  // (256 - 0xD6) * 2.4 ms = 101 ms
constexpr uint8_t GAIN_4X = 0x01;
}  // namespace

void ColorReading::toJson(JsonObject o) const {
  o["ok"] = ok;
  o["name"] = name;
  o["nearest"] = nearest;
  o["distance"] = distance;
  o["tolerance"] = tolerance;
  o["margin"] = margin;
  JsonObject raw = o["raw"].to<JsonObject>();
  raw["r"] = r;
  raw["g"] = g;
  raw["b"] = b;
  raw["c"] = c;
  JsonArray n = o["normalized"].to<JsonArray>();
  n.add(nr);
  n.add(ng);
  n.add(nb);
}

bool ColorSensor::begin() {
  M5.Ex_I2C.begin();
  uint8_t id = M5.Ex_I2C.readRegister8(cfg::TCS_ADDR, CMD | REG_ID, I2C_FREQ);
  _ok = (id == 0x44 || id == 0x4D || id == 0x10);  // TCS34721/5 = 0x44, TCS34723/7 = 0x4D
  if (!_ok) return false;
  M5.Ex_I2C.writeRegister8(cfg::TCS_ADDR, CMD | REG_ATIME, ATIME_100MS, I2C_FREQ);
  M5.Ex_I2C.writeRegister8(cfg::TCS_ADDR, CMD | REG_CONTROL, GAIN_4X, I2C_FREQ);
  M5.Ex_I2C.writeRegister8(cfg::TCS_ADDR, CMD | REG_ENABLE, 0x01, I2C_FREQ);  // power on
  delay(3);
  M5.Ex_I2C.writeRegister8(cfg::TCS_ADDR, CMD | REG_ENABLE, 0x03, I2C_FREQ);  // power + ADC
  load();
  return true;
}

bool ColorSensor::readRaw(uint16_t& r, uint16_t& g, uint16_t& b, uint16_t& c) {
  uint32_t t0 = millis();
  while (millis() - t0 < 300) {  // wait for a fresh integration
    uint8_t st = M5.Ex_I2C.readRegister8(cfg::TCS_ADDR, CMD | REG_STATUS, I2C_FREQ);
    if (st & 0x01) break;
    delay(5);
  }
  uint8_t d[8];
  if (!M5.Ex_I2C.readRegister(cfg::TCS_ADDR, CMD | AUTO_INC | REG_CDATAL, d, 8, I2C_FREQ)) return false;
  c = d[0] | (d[1] << 8);
  r = d[2] | (d[3] << 8);
  g = d[4] | (d[5] << 8);
  b = d[6] | (d[7] << 8);
  return true;
}

ColorReading ColorSensor::read(int samples) {
  ColorReading rd;
  if (!_ok && !begin()) return rd;
  uint32_t sr = 0, sg = 0, sb = 0, sc = 0;
  int n = 0;
  for (int i = 0; i < samples; i++) {
    uint16_t r, g, b, c;
    if (readRaw(r, g, b, c)) {
      sr += r; sg += g; sb += b; sc += c;
      n++;
    }
    delay(110);  // next integration
  }
  if (!n) return rd;
  rd.ok = true;
  rd.r = sr / n; rd.g = sg / n; rd.b = sb / n; rd.c = sc / n;
  float cc = rd.c > 0 ? (float)rd.c : 1.0f;
  rd.nr = rd.r / cc; rd.ng = rd.g / cc; rd.nb = rd.b / cc;
  rd.atMs = millis();
  classify(rd);
  return rd;
}

// Distance = colour (normalised r,g,b) plus a brightness term so white/grey/black separate.
float ColorSensor::dist(const Sample& a, const Sample& b) {
  return sqrtf(sq(a.nr - b.nr) + sq(a.ng - b.ng) + sq(a.nb - b.nb)) + cfg::COLOR_BRIGHTNESS_WEIGHT * fabsf(a.lc - b.lc);
}

// A colour accepts readings up to this far from its nearest sample: at least COLOR_TOLERANCE_MIN, wider if
// its own samples are spread out.
float ColorSensor::Ref::tolerance() const {
  float spread = 0;
  for (size_t i = 0; i < samples.size(); i++)
    for (size_t j = i + 1; j < samples.size(); j++) spread = max(spread, dist(samples[i], samples[j]));
  return max(cfg::COLOR_TOLERANCE_MIN, cfg::COLOR_TOLERANCE_SPREAD * spread);
}

void ColorSensor::classify(ColorReading& rd) const {
  Sample x{rd.nr, rd.ng, rd.nb, logf((float)rd.c + 1.0f)};
  float best = 1e9, second = 1e9;
  const Ref* bestRef = nullptr;
  for (auto& ref : _refs) {
    float d = 1e9;
    for (auto& s : ref.samples) d = min(d, dist(x, s));
    if (d < best) { second = best; best = d; bestRef = &ref; }
    else if (d < second) second = d;
  }
  if (!bestRef) return;
  rd.nearest = bestRef->name;
  rd.distance = best;
  rd.tolerance = bestRef->tolerance();
  rd.margin = _refs.size() > 1 ? second - best : -1;
  if (best <= rd.tolerance) rd.name = bestRef->name;   // else: no taught colour looks like this
}

int ColorSensor::teach(const String& name, const ColorReading& r) {
  if (!r.ok || name.isEmpty()) return 0;
  Sample s{r.nr, r.ng, r.nb, logf((float)r.c + 1.0f)};
  Ref* ref = nullptr;
  for (auto& x : _refs)
    if (x.name == name) ref = &x;
  if (!ref) {
    _refs.push_back({name, {}});
    ref = &_refs.back();
  }
  if ((int)ref->samples.size() >= cfg::COLOR_MAX_SAMPLES) ref->samples.erase(ref->samples.begin());
  ref->samples.push_back(s);
  int n = ref->samples.size();
  save();
  return n;
}

int ColorSensor::samplesOf(const String& name) const {
  for (auto& x : _refs)
    if (x.name == name) return x.samples.size();
  return 0;
}

bool ColorSensor::forget(const String& name) {
  for (size_t i = 0; i < _refs.size(); i++)
    if (_refs[i].name == name) {
      _refs.erase(_refs.begin() + i);
      save();
      return true;
    }
  return false;
}

void ColorSensor::clear() {
  _refs.clear();
  save();
}

bool ColorSensor::knows(const String& name) const {
  for (auto& ref : _refs)
    if (ref.name == name) return true;
  return false;
}

void ColorSensor::referencesToJson(JsonObject o) const {
  for (auto& ref : _refs) {
    JsonArray a = o[ref.name].to<JsonArray>();
    for (auto& s : ref.samples) {
      JsonArray v = a.add<JsonArray>();
      v.add(s.nr); v.add(s.ng); v.add(s.nb); v.add(s.lc);
    }
  }
}

void ColorSensor::load() {
  Preferences p;
  p.begin("bw-colors", true);
  String s = p.getString("refs", "{}");
  p.end();
  JsonDocument doc;
  if (deserializeJson(doc, s)) return;
  _refs.clear();
  for (JsonPair kv : doc.as<JsonObject>()) {
    Ref ref{String(kv.key().c_str()), {}};
    for (JsonArray v : kv.value().as<JsonArray>())
      if (v.size() == 4) ref.samples.push_back({v[0], v[1], v[2], v[3]});
    if (!ref.samples.empty()) _refs.push_back(ref);
  }
}

void ColorSensor::save() const {
  JsonDocument doc;
  referencesToJson(doc.to<JsonObject>());
  String s;
  serializeJson(doc, s);
  Preferences p;
  p.begin("bw-colors", false);
  p.putString("refs", s);
  p.end();
}
