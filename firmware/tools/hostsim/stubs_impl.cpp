#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <chrono>
#include <thread>
static auto t0 = std::chrono::steady_clock::now();
unsigned long millis() { return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(); }
void delay(unsigned long ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
HardwareSerial Serial, Serial2; EspClass ESP; WiFiClass WiFi; MDNSClass MDNS; M5Class M5;
namespace fonts { const GFXfont Font0, Font2, Font4, FreeSansBold24pt7b, FreeSansBold18pt7b, FreeSansBold12pt7b, FreeSansBold9pt7b, FreeSans9pt7b, FreeSans12pt7b; }
#include <cstdarg>
FILE* gfxLog = nullptr;
void GFX::L(const char* f, ...) const { if (!gfxLog) return; va_list a; va_start(a, f); vfprintf(gfxLog, f, a); fputc('\n', gfxLog); va_end(a); }
void GFX::setFont(const lgfx::IFont* f) {
  using namespace fonts;
  font = f == &Font0 ? 0 : f == &FreeSans9pt7b ? 1 : f == &FreeSansBold9pt7b ? 2 : f == &Font2 ? 2 : f == &FreeSans12pt7b ? 3
       : f == &FreeSansBold12pt7b ? 4 : f == &FreeSansBold18pt7b ? 5 : 6; }
#include <freertos/semphr.h>
#include <mutex>
void vTaskDelay(TickType_t ms) { delay(ms); }
int xTaskCreatePinnedToCore(void (*f)(void*), const char*, uint32_t, void* a, int, TaskHandle_t*, int) { std::thread(f, a).detach(); return 1; }
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return new std::recursive_mutex; }
int xSemaphoreTakeRecursive(SemaphoreHandle_t m, TickType_t) { ((std::recursive_mutex*)m)->lock(); return 1; }
int xSemaphoreGiveRecursive(SemaphoreHandle_t m) { ((std::recursive_mutex*)m)->unlock(); return 1; }
