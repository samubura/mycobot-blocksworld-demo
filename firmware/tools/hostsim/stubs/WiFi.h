#pragma once
#include <Arduino.h>
#define WIFI_STA 1
#define WL_CONNECTED 3
struct WiFiClass { void mode(int) {} bool setHostname(const char*) { return true; } bool setSleep(bool) { return true; }
  bool setAutoReconnect(bool) { return true; } void begin(const char*, const char*) {} int status() { return 0; }
  bool isConnected() { return false; } IPAddress localIP() { return {}; } String macAddress() { return ""; } };
extern WiFiClass WiFi;
