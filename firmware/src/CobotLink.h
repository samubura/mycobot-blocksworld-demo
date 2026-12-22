// Serial protocol between the M5 Basic and the Atom of a myCobot 280 (M5).
// Frame: FE FE <len> <cmd> <data...> FA, len = data bytes + 2.
// Values are int16 big-endian: mm x10 for x/y/z, degrees x100 for angles.
// Command codes from Elephant Robotics' pymycobot (ProtocolCode).
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace proto {
constexpr uint8_t HEADER = 0xFE, FOOTER = 0xFA;
constexpr uint8_t GET_ERROR_INFO = 0x07;
constexpr uint8_t POWER_ON = 0x10;
constexpr uint8_t RELEASE_ALL_SERVOS = 0x13;
constexpr uint8_t GET_ANGLES = 0x20;
constexpr uint8_t SEND_ANGLES = 0x22;
constexpr uint8_t GET_COORDS = 0x23;
constexpr uint8_t SEND_COORDS = 0x25;
constexpr uint8_t STOP = 0x29;
constexpr uint8_t IS_IN_POSITION = 0x2A;
constexpr uint8_t IS_MOVING = 0x2B;
constexpr uint8_t GET_GRIPPER_VALUE = 0x65;
constexpr uint8_t SET_GRIPPER_STATE = 0x66;
constexpr uint8_t SET_GRIPPER_VALUE = 0x67;
constexpr uint8_t IS_GRIPPER_MOVING = 0x69;
constexpr uint8_t SET_COLOR = 0x6A;
constexpr uint8_t GRIPPER_ADAPTIVE = 1;
}  // namespace proto

class CobotLink {
 public:
  void begin(HardwareSerial& port, int rx, int tx, uint32_t baud);

  // Low level: send a frame; if reply != nullptr wait for the matching reply frame.
  // Returns the number of reply data bytes, or -1 on timeout / no reply.
  int transact(uint8_t cmd, const uint8_t* data, size_t len, uint8_t* reply, size_t replyMax,
               uint32_t timeoutMs = 60);

  // Robot
  bool powerOn();
  bool releaseServos();
  bool stop();
  bool getCoords(float out[6]);
  bool getAngles(float out[6]);
  bool sendCoords(const float c[6], int speed, bool linear);
  bool sendAngles(const float a[6], int speed);
  int isInPosition(const float c[6]);   // 1 yes, 0 no, -1 unknown
  int isMoving();                       // 1 yes, 0 no, -1 unknown
  int errorInfo();                      // 0 ok, 1..6 joint limit, 16..19 collision, 32 no IK, 33..34 no linear path, -1 unknown

  // Adaptive gripper (plugged into the Atom)
  bool gripperOpen(int speed);
  bool gripperClose(int speed);
  bool gripperValue(int value, int speed);
  int getGripperValue();                // 0..100, -1 unknown
  int isGripperMoving();

  // Atom LED matrix
  bool setColor(uint8_t r, uint8_t g, uint8_t b);

  bool connected() const { return _lastReplyMs != 0 && millis() - _lastReplyMs < 5000; }

 private:
  bool sendOnly(uint8_t cmd, const uint8_t* data, size_t len);
  int readFrame(uint8_t cmd, uint8_t* reply, size_t replyMax, uint32_t timeoutMs);
  static void putI16(uint8_t* p, int v);
  static int getI16(const uint8_t* p);

  HardwareSerial* _port = nullptr;
  SemaphoreHandle_t _mutex = nullptr;
  uint32_t _lastReplyMs = 0;
};

extern CobotLink cobot;
