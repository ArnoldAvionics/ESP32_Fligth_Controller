// mpu6050.h - schlanker MPU6050-Treiber (I2C, 1 kHz, +-2000 deg/s, +-8 g)
#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "../core/fcmath.h"

class Mpu6050 {
public:
    // dlpfCfg: 0..6 (2 = 98 Hz). Rueckgabe false = nicht gefunden
    bool begin(TwoWire& wire, uint8_t addr, uint8_t dlpfCfg);
    // Liefert Werte bereits im Koerpersystem (x vorne, y rechts, z unten)
    bool read(fc::Vec3& gyroDps, fc::Vec3& accG);
    uint8_t whoAmI() const { return who_; }
    // 0..3 = Chip um 0/90/180/270 Grad im Uhrzeigersinn gedreht, +4 = kopfueber
    void setAlign(int align) { align_ = align; }
    uint32_t errors() const { return errors_; }

private:
    bool writeReg(uint8_t reg, uint8_t val);
    bool readRegs(uint8_t reg, uint8_t* buf, size_t n);
    fc::Vec3 toBody(float cx, float cy, float cz) const;

    TwoWire* wire_ = nullptr;
    uint8_t addr_ = 0x68;
    uint8_t who_ = 0;
    int align_ = 0;
    uint32_t errors_ = 0;
};
