#pragma once
#include <Arduino.h>
namespace lgfx { struct IFont {}; }
namespace fonts { struct GFXfont : lgfx::IFont {}; extern const GFXfont Font0, Font2, Font4, FreeSansBold24pt7b, FreeSansBold18pt7b,
  FreeSansBold12pt7b, FreeSansBold9pt7b, FreeSans9pt7b, FreeSans12pt7b; }
enum textdatum_t { top_left, top_center, middle_left, middle_center, middle_right, bottom_center };
constexpr uint16_t TFT_BLACK = 0x0000, TFT_WHITE = 0xFFFF, TFT_YELLOW = 0xFFE0, TFT_LIGHTGREY = 0xD69A, TFT_DARKGREY = 0x7BEF; 
extern FILE* gfxLog;
struct GFX {
  int font = 2;
  static uint16_t color565(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
  void L(const char* f, ...) const;
  void setRotation(int) {} void fillScreen(uint16_t c) { L("fillScreen %d", c); } void setTextDatum(textdatum_t d) { L("datum %d", (int)d); }
  void setTextColor(uint16_t c) { L("tcolor %d", c); } void setTextColor(uint16_t c, uint16_t) { L("tcolor %d", c); }
  void setFont(const lgfx::IFont* f);
  size_t drawString(const char* s, int x, int y) { L("text %d %d %d|%s", x, y, font, s); return 0; }
  size_t drawString(const String& s, int x, int y) { return drawString(s.c_str(), x, y); }
  int textWidth(const char* s) { static const int w[] = {6, 7, 8, 9, 12, 16, 21}; return strlen(s) * w[font]; } int textWidth(const String& s) { return textWidth(s.c_str()); }
  void fillRect(int x, int y, int w, int h, uint16_t c) { L("fillRect %d %d %d %d %d", x, y, w, h, c); }
  void drawRect(int x, int y, int w, int h, uint16_t c) { L("drawRect %d %d %d %d %d", x, y, w, h, c); }
  void fillRoundRect(int x, int y, int w, int h, int, uint16_t c) { fillRect(x, y, w, h, c); }
  void drawRoundRect(int x, int y, int w, int h, int, uint16_t c) { drawRect(x, y, w, h, c); }
  void drawCircle(int x, int y, int r, uint16_t c) { L("drawCircle %d %d %d %d", x, y, r, c); }
  void fillCircle(int x, int y, int r, uint16_t c) { L("fillCircle %d %d %d %d", x, y, r, c); }
  void drawLine(int a, int b, int c, int d, uint16_t col) { L("line %d %d %d %d %d", a, b, c, d, col); }
  void drawFastVLine(int x, int y, int h, uint16_t c) { drawLine(x, y, x, y + h, c); }
};
struct M5Canvas : GFX { M5Canvas(GFX*) {} void setColorDepth(int) {} void* createSprite(int, int) { return this; }
  void fillSprite(uint16_t c) { L("FRAME"); L("fillScreen %d", c); } void pushSprite(int, int) { L("PUSH"); } };
struct I2C_Class { bool begin() { return true; } uint8_t readRegister8(uint8_t, uint8_t, uint32_t) { return 0; }
  bool writeRegister8(uint8_t, uint8_t, uint8_t, uint32_t) { return true; }
  bool readRegister(uint8_t, uint8_t, uint8_t*, size_t, uint32_t) { return true; } };
struct Button_Class {   // tests set the flags; each is reported once
  bool pressed = false, clicked = false, held = false;
  bool wasPressed() { bool r = pressed; pressed = false; return r; }
  bool wasClicked() { bool r = clicked; clicked = false; return r; }
  bool wasHold() { bool r = held; held = false; return r; }
  void setHoldThresh(uint32_t) {}
};
struct config_t { uint32_t serial_baudrate; bool internal_imu, internal_spk; };
struct M5Class { GFX Display; I2C_Class Ex_I2C; Button_Class BtnA, BtnB, BtnC; config_t config() { return {}; }
  void begin(const config_t&) {} void update() {} };
extern M5Class M5;
