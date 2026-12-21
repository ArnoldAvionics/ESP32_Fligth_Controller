#pragma once
#include "Arduino.h"
class TwoWire : public Stream {
 public:
  bool begin(int sda, int scl, uint32_t frequency = 0);
  bool end();
  void setTimeOut(uint16_t timeOutMillis);
  void beginTransmission(uint16_t address);
  uint8_t endTransmission(bool sendStop);
  uint8_t endTransmission();
  size_t requestFrom(uint16_t address, size_t size, bool sendStop);
  uint8_t requestFrom(uint16_t address, uint8_t size, bool sendStop);
  uint8_t requestFrom(uint16_t address, uint8_t size, uint8_t sendStop);
  size_t requestFrom(uint8_t address, size_t len, bool stopBit);
  uint8_t requestFrom(uint16_t address, uint8_t size);
  uint8_t requestFrom(uint8_t address, uint8_t size, uint8_t sendStop);
  uint8_t requestFrom(uint8_t address, uint8_t size);
  uint8_t requestFrom(int address, int size, int sendStop);
  uint8_t requestFrom(int address, int size);
  size_t write(uint8_t) override;
  int available() override; int read() override;
};
extern TwoWire Wire;
