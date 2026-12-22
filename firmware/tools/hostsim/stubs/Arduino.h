#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <cmath>
#include <string>
#include <algorithm>
#include <functional>
using std::min; using std::max;
typedef uint8_t byte;
class __FlashStringHelper;
class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float v, unsigned d = 2) { char b[32]; snprintf(b, 32, "%.*f", d, v); s = b; }
  String(double v, unsigned d = 2) { char b[32]; snprintf(b, 32, "%.*f", d, v); s = b; }
  const char* c_str() const { return s.c_str(); }
  unsigned length() const { return s.size(); }
  bool isEmpty() const { return s.empty(); }
  bool equalsIgnoreCase(const String& o) const { return strcasecmp(s.c_str(), o.s.c_str()) == 0; }
  String substring(unsigned a) const { return a >= s.size() ? String() : String(s.substr(a)); }
  String substring(unsigned a, unsigned b) const { return a >= s.size() ? String() : String(s.substr(a, b - a)); }
  int indexOf(const char* x) const { auto p = s.find(x); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(const String& x) const { return indexOf(x.c_str()); }
  bool startsWith(const char* x) const { return s.rfind(x, 0) == 0; }
  long toInt() const { return atol(s.c_str()); }
  void toUpperCase() { for (auto& c : s) c = toupper(c); }
  bool concat(const char* c) { s += c; return true; }
  bool concat(const char* c, unsigned n) { s.append(c, n); return true; }
  bool concat(char c) { s += c; return true; }
  bool reserve(unsigned n) { s.reserve(n); return true; }
  char operator[](unsigned i) const { return s[i]; }
  const char* begin() const { return s.data(); }
  const char* end() const { return s.data() + s.size(); }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += o; return *this; }
  String& operator+=(char o) { s += o; return *this; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator==(const char* o) const { return s == o; }
  bool operator!=(const String& o) const { return s != o.s; }
  bool operator!=(const char* o) const { return s != o; }
  bool operator<(const String& o) const { return s < o.s; }
};
inline String operator+(const String& a, const String& b) { return String(a.s + b.s); }
inline String operator+(const String& a, const char* b) { return String(a.s + b); }
inline String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
inline String operator+(const String& a, int b) { return a + String(b); }
inline String operator+(const String& a, unsigned b) { return a + String(b); }
inline String operator+(const String& a, unsigned long b) { return a + String(b); }
inline String operator+(const String& a, long b) { return a + String(b); }
inline String operator+(const String& a, char b) { return a + String(b); }
unsigned long millis();
void delay(unsigned long);
template <class T, class L, class H> T constrain(T x, L l, H h) { return x < l ? l : (x > h ? h : x); }
#define degrees(r) ((r) * 57.29577951308232)
#define radians(d) ((d) * 0.017453292519943295)
#define sq(x) ((x)*(x))
struct Print { virtual size_t write(uint8_t) { return 1; } size_t write(const uint8_t*, size_t n) { return n; } };
#include <deque>
#include <mutex>
struct HardwareSerial : Print {
  std::function<void(uint8_t)> onWrite; std::deque<uint8_t> in; std::mutex m;
  void begin(unsigned long, int = 0, int = -1, int = -1) {}
  int available() { std::lock_guard<std::mutex> l(m); return in.size(); }
  int read() { std::lock_guard<std::mutex> l(m); if (in.empty()) return -1; int b = in.front(); in.pop_front(); return b; }
  void push(const uint8_t* p, size_t n) { std::lock_guard<std::mutex> l(m); for (size_t i = 0; i < n; i++) in.push_back(p[i]); }
  void flush() {}
  size_t write(uint8_t b) override { if (onWrite) onWrite(b); return 1; }
  size_t write(const uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) write(p[i]); return n; }
  int printf(const char*, ...) { return 0; } void println(const char*) {} void println(const String&) {}
};
extern HardwareSerial Serial, Serial2;
#define SERIAL_8N1 0
struct EspClass { uint32_t getFreeHeap() { return 0; } };
extern EspClass ESP;
struct IPAddress { String toString() const { return "0.0.0.0"; } };
