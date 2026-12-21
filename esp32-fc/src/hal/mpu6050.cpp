#include "mpu6050.h"

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_WHO_AM_I = 0x75;
constexpr float GYRO_LSB_PER_DPS = 16.4f;  // +-2000 deg/s
constexpr float ACC_LSB_PER_G = 4096.0f;   // +-8 g
}  // namespace

bool Mpu6050::writeReg(uint8_t reg, uint8_t val) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    wire_->write(val);
    return wire_->endTransmission(true) == 0;
}

bool Mpu6050::readRegs(uint8_t reg, uint8_t* buf, size_t n) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return false;
    if (wire_->requestFrom((uint16_t)addr_, n, true) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)wire_->read();
    return true;
}

bool Mpu6050::begin(TwoWire& wire, uint8_t addr, uint8_t dlpfCfg) {
    wire_ = &wire;
    addr_ = addr;
    if (!readRegs(REG_WHO_AM_I, &who_, 1)) return false;
    // Original 0x68; viele Klone melden 0x70, 0x72, 0x98 usw. -> nur warnen, nicht abbrechen
    if (!writeReg(REG_PWR_MGMT_1, 0x80)) return false;  // Reset
    delay(100);
    bool ok = true;
    ok &= writeReg(REG_PWR_MGMT_1, 0x01);               // PLL mit Gyro-X als Takt
    delay(10);
    ok &= writeReg(REG_SMPLRT_DIV, 0x00);               // 1 kHz (mit DLPF)
    ok &= writeReg(REG_CONFIG, dlpfCfg & 0x07);
    ok &= writeReg(REG_GYRO_CONFIG, 0x18);              // +-2000 deg/s
    ok &= writeReg(REG_ACCEL_CONFIG, 0x10);             // +-8 g
    delay(20);
    return ok;
}

fc::Vec3 Mpu6050::toBody(float cx, float cy, float cz) const {
    // Chip: z nach oben. Koerper: z nach unten.
    float nx, ny, nz;
    if (align_ & 4) { nx = cx; ny = cy; nz = cz; }        // Chip kopfueber
    else { nx = cx; ny = -cy; nz = -cz; }                 // Chip normal
    fc::Vec3 v;
    v.z = nz;
    switch (align_ & 3) {
        case 1: v.x = -ny; v.y = nx; break;   // 90 Grad im Uhrzeigersinn
        case 2: v.x = -nx; v.y = -ny; break;  // 180
        case 3: v.x = ny; v.y = -nx; break;   // 270
        default: v.x = nx; v.y = ny; break;   // Chip-X zeigt nach vorne
    }
    return v;
}

bool Mpu6050::read(fc::Vec3& gyroDps, fc::Vec3& accG) {
    uint8_t b[14];
    if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) { errors_++; return false; }
    auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
    const float ax = s16(0) / ACC_LSB_PER_G, ay = s16(2) / ACC_LSB_PER_G, az = s16(4) / ACC_LSB_PER_G;
    const float gx = s16(8) / GYRO_LSB_PER_DPS, gy = s16(10) / GYRO_LSB_PER_DPS, gz = s16(12) / GYRO_LSB_PER_DPS;
    // Plausibilitaet: komplett 0 oder -1 bedeutet meist Busfehler
    if ((ax == 0 && ay == 0 && az == 0) || (s16(0) == -1 && s16(2) == -1 && s16(4) == -1)) { errors_++; return false; }
    accG = toBody(ax, ay, az);
    gyroDps = toBody(gx, gy, gz);
    return true;
}
