#include "CobotLink.h"

CobotLink cobot;

void CobotLink::begin(HardwareSerial& port, int rx, int tx, uint32_t baud) {
  _port = &port;
  _port->begin(baud, SERIAL_8N1, rx, tx);
  _mutex = xSemaphoreCreateRecursiveMutex();
}

void CobotLink::putI16(uint8_t* p, int v) {
  int16_t s = (int16_t)constrain(v, -32768, 32767);
  p[0] = (uint8_t)((s >> 8) & 0xFF);
  p[1] = (uint8_t)(s & 0xFF);
}

int CobotLink::getI16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }

bool CobotLink::sendOnly(uint8_t cmd, const uint8_t* data, size_t len) {
  if (!_port) return false;
  uint8_t head[4] = {proto::HEADER, proto::HEADER, (uint8_t)(len + 2), cmd};
  while (_port->available()) _port->read();  // drop stale bytes
  _port->write(head, 4);
  if (len) _port->write(data, len);
  _port->write(proto::FOOTER);
  _port->flush();
  return true;
}

// Waits for FE FE len cmd ... FA with the same cmd; copies the data bytes.
int CobotLink::readFrame(uint8_t cmd, uint8_t* reply, size_t replyMax, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  uint8_t buf[64];
  size_t n = 0;
  while (millis() - t0 < timeoutMs) {
    while (_port->available() && n < sizeof(buf)) buf[n++] = (uint8_t)_port->read();
    for (size_t i = 0; i + 4 <= n; i++) {
      if (buf[i] != proto::HEADER || buf[i + 1] != proto::HEADER) continue;
      uint8_t len = buf[i + 2];
      if (len < 2) continue;
      size_t frameEnd = i + 2 + len;  // index of the footer
      if (frameEnd >= n) break;       // incomplete, keep reading
      if (buf[i + 3] != cmd) continue;
      size_t dlen = len - 2;
      size_t copy = dlen < replyMax ? dlen : replyMax;
      if (reply && copy) memcpy(reply, &buf[i + 4], copy);
      _lastReplyMs = millis();
      return (int)dlen;
    }
    if (n >= sizeof(buf)) {  // shift out garbage
      memmove(buf, buf + 32, n - 32);
      n -= 32;
    }
    delay(1);
  }
  return -1;
}

int CobotLink::transact(uint8_t cmd, const uint8_t* data, size_t len, uint8_t* reply, size_t replyMax,
                        uint32_t timeoutMs) {
  if (!_port) return -1;
  xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
  int r = -1;
  for (int attempt = 0; attempt < (reply ? 3 : 1); attempt++) {
    sendOnly(cmd, data, len);
    // Recent Atom firmware answers every command; older firmware only answers queries.
    r = readFrame(cmd, reply, replyMax, timeoutMs);
    if (r >= 0 || !reply) break;
  }
  xSemaphoreGiveRecursive(_mutex);
  return r;
}

bool CobotLink::powerOn() { return transact(proto::POWER_ON, nullptr, 0, nullptr, 0, 40), true; }
bool CobotLink::releaseServos() { return transact(proto::RELEASE_ALL_SERVOS, nullptr, 0, nullptr, 0, 40), true; }
bool CobotLink::stop() { return transact(proto::STOP, nullptr, 0, nullptr, 0, 40), true; }

bool CobotLink::getCoords(float out[6]) {
  uint8_t r[12];
  if (transact(proto::GET_COORDS, nullptr, 0, r, sizeof(r), 80) < 12) return false;
  for (int i = 0; i < 3; i++) out[i] = getI16(&r[2 * i]) / 10.0f;
  for (int i = 3; i < 6; i++) out[i] = getI16(&r[2 * i]) / 100.0f;
  return true;
}

bool CobotLink::getAngles(float out[6]) {
  uint8_t r[12];
  if (transact(proto::GET_ANGLES, nullptr, 0, r, sizeof(r), 80) < 12) return false;
  for (int i = 0; i < 6; i++) out[i] = getI16(&r[2 * i]) / 100.0f;
  return true;
}

bool CobotLink::sendCoords(const float c[6], int speed, bool linear) {
  uint8_t d[14];
  for (int i = 0; i < 3; i++) putI16(&d[2 * i], (int)lroundf(c[i] * 10.0f));
  for (int i = 3; i < 6; i++) putI16(&d[2 * i], (int)lroundf(c[i] * 100.0f));
  d[12] = (uint8_t)constrain(speed, 1, 100);
  d[13] = linear ? 1 : 0;
  transact(proto::SEND_COORDS, d, sizeof(d), nullptr, 0, 40);
  return true;
}

bool CobotLink::sendAngles(const float a[6], int speed) {
  uint8_t d[13];
  for (int i = 0; i < 6; i++) putI16(&d[2 * i], (int)lroundf(a[i] * 100.0f));
  d[12] = (uint8_t)constrain(speed, 1, 100);
  transact(proto::SEND_ANGLES, d, sizeof(d), nullptr, 0, 40);
  return true;
}

int CobotLink::isInPosition(const float c[6]) {
  uint8_t d[13], r[2];
  for (int i = 0; i < 3; i++) putI16(&d[2 * i], (int)lroundf(c[i] * 10.0f));
  for (int i = 3; i < 6; i++) putI16(&d[2 * i], (int)lroundf(c[i] * 100.0f));
  d[12] = 1;  // 1 = coords
  int n = transact(proto::IS_IN_POSITION, d, sizeof(d), r, sizeof(r), 60);
  return n >= 1 ? (r[0] == 1 ? 1 : 0) : -1;
}

int CobotLink::isMoving() {
  uint8_t r[2];
  int n = transact(proto::IS_MOVING, nullptr, 0, r, sizeof(r), 60);
  return n >= 1 ? (r[0] ? 1 : 0) : -1;
}

int CobotLink::errorInfo() {
  uint8_t r[2];
  int n = transact(proto::GET_ERROR_INFO, nullptr, 0, r, sizeof(r), 60);
  return n >= 1 ? r[0] : -1;
}

bool CobotLink::gripperOpen(int speed) {
  uint8_t d[3] = {0, (uint8_t)constrain(speed, 1, 100), proto::GRIPPER_ADAPTIVE};
  transact(proto::SET_GRIPPER_STATE, d, sizeof(d), nullptr, 0, 40);
  return true;
}

bool CobotLink::gripperClose(int speed) {
  uint8_t d[3] = {1, (uint8_t)constrain(speed, 1, 100), proto::GRIPPER_ADAPTIVE};
  transact(proto::SET_GRIPPER_STATE, d, sizeof(d), nullptr, 0, 40);
  return true;
}

bool CobotLink::gripperValue(int value, int speed) {
  uint8_t d[3] = {(uint8_t)constrain(value, 0, 100), (uint8_t)constrain(speed, 1, 100), proto::GRIPPER_ADAPTIVE};
  transact(proto::SET_GRIPPER_VALUE, d, sizeof(d), nullptr, 0, 40);
  return true;
}

int CobotLink::getGripperValue() {
  uint8_t d[1] = {proto::GRIPPER_ADAPTIVE}, r[2];
  int n = transact(proto::GET_GRIPPER_VALUE, d, sizeof(d), r, sizeof(r), 60);
  if (n >= 2) return getI16(r);
  if (n == 1) return r[0];
  return -1;
}

int CobotLink::isGripperMoving() {
  uint8_t r[2];
  int n = transact(proto::IS_GRIPPER_MOVING, nullptr, 0, r, sizeof(r), 60);
  return n >= 1 ? (r[0] ? 1 : 0) : -1;
}

bool CobotLink::setColor(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t d[3] = {r, g, b};
  transact(proto::SET_COLOR, d, sizeof(d), nullptr, 0, 30);
  return true;
}
