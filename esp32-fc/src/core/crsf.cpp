#include "crsf.h"

#include <cstring>

#include "fcmath.h"

namespace fc {

uint8_t crsfCrc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

static bool validAddress(uint8_t a) {
    // 0xC8 = Flight Controller (ELRS-Empfaenger), weitere Adressen tolerieren
    return a == 0xC8 || a == 0xEE || a == 0xEA || a == 0xEC;
}

bool CrsfParser::feed(uint8_t b, uint32_t nowUs) {
    // Frames kommen am Stueck; laengere Pause mitten im Frame -> neu synchronisieren
    if (pos_ > 0 && (uint32_t)(nowUs - lastByteUs_) > 1500) pos_ = 0;
    lastByteUs_ = nowUs;

    if (pos_ == 0) {
        if (!validAddress(b)) return false;
        frameStartUs_ = nowUs;
        buf_[pos_++] = b;
        return false;
    }
    if (pos_ == 1) {
        // Laenge = Typ + Nutzdaten + CRC, max. Frame 64 Byte
        if (b < 2 || b > 62) { pos_ = 0; return false; }
        buf_[pos_++] = b;
        return false;
    }
    buf_[pos_++] = b;
    const uint8_t total = (uint8_t)(buf_[1] + 2);
    if (pos_ < total) return false;

    pos_ = 0;
    const uint8_t crc = crsfCrc8(&buf_[2], buf_[1] - 1);
    if (crc != buf_[total - 1]) { crcErrors_++; return false; }
    rcReady_ = false;
    handleFrame();
    return rcReady_;
}

void CrsfParser::handleFrame() {
    const uint8_t type = buf_[2];
    const uint8_t* p = &buf_[3];
    const uint8_t payloadLen = (uint8_t)(buf_[1] - 2);

    if (type == kCrsfTypeRcChannels && payloadLen == 22) {
        // 16 Kanaele x 11 Bit, LSB zuerst
        uint32_t acc = 0;
        int bits = 0, idx = 0;
        for (int i = 0; i < 22 && idx < 16; i++) {
            acc |= (uint32_t)p[i] << bits;
            bits += 8;
            while (bits >= 11 && idx < 16) {
                ch_[idx++] = (uint16_t)(acc & 0x7FF);
                acc >>= 11;
                bits -= 11;
            }
        }
        lastRcUs_ = frameStartUs_;
        rcFrames_++;
        rcReady_ = true;
    } else if (type == kCrsfTypeLinkStats && payloadLen >= 10) {
        link_.uplinkRssi1 = p[0];
        link_.uplinkRssi2 = p[1];
        link_.uplinkLq = p[2];
        link_.uplinkSnr = (int8_t)p[3];
        link_.activeAntenna = p[4];
        link_.rfMode = p[5];
        link_.txPower = p[6];
        link_.downlinkRssi = p[7];
        link_.downlinkLq = p[8];
        link_.downlinkSnr = (int8_t)p[9];
        hasLink_ = true;
    }
    // andere Frames (Ping, Parameter, ...) werden ignoriert
}

float CrsfParser::toSigned(uint16_t v) {
    return clampf(((float)v - (float)kCrsfChMid) / 819.5f, -1.0f, 1.0f);
}

float CrsfParser::toUnit(uint16_t v) {
    return clampf(((float)v - (float)kCrsfChMin) / (float)(kCrsfChMax - kCrsfChMin), 0.0f, 1.0f);
}

static size_t finishFrame(uint8_t* buf, uint8_t type, size_t payloadLen) {
    buf[0] = kCrsfAddrFc;
    buf[1] = (uint8_t)(payloadLen + 2);
    buf[2] = type;
    buf[3 + payloadLen] = crsfCrc8(&buf[2], payloadLen + 1);
    return payloadLen + 4;
}

static void put16be(uint8_t* p, int32_t v) {
    p[0] = (uint8_t)((v >> 8) & 0xFF);
    p[1] = (uint8_t)(v & 0xFF);
}

size_t crsfBuildBattery(uint8_t* buf, float volts, float amps, uint32_t mahUsed, uint8_t percent) {
    uint8_t* p = &buf[3];
    put16be(&p[0], (int32_t)clampf(volts * 10.0f + 0.5f, 0, 65535));  // 0.1 V
    put16be(&p[2], (int32_t)clampf(amps * 10.0f + 0.5f, 0, 65535));   // 0.1 A
    p[4] = (uint8_t)((mahUsed >> 16) & 0xFF);
    p[5] = (uint8_t)((mahUsed >> 8) & 0xFF);
    p[6] = (uint8_t)(mahUsed & 0xFF);
    p[7] = percent;
    return finishFrame(buf, kCrsfTypeBattery, 8);
}

size_t crsfBuildAttitude(uint8_t* buf, float pitchRad, float rollRad, float yawRad) {
    uint8_t* p = &buf[3];
    put16be(&p[0], (int16_t)(pitchRad * 10000.0f));  // 100 urad
    put16be(&p[2], (int16_t)(rollRad * 10000.0f));
    put16be(&p[4], (int16_t)(yawRad * 10000.0f));
    return finishFrame(buf, kCrsfTypeAttitude, 6);
}

size_t crsfBuildFlightMode(uint8_t* buf, const char* mode) {
    size_t n = strlen(mode);
    if (n > 14) n = 14;
    memcpy(&buf[3], mode, n);
    buf[3 + n] = 0;  // nullterminiert
    return finishFrame(buf, kCrsfTypeFlightMode, n + 1);
}

size_t crsfBuildRcChannels(uint8_t* buf, const uint16_t ch[16]) {
    uint8_t* p = &buf[3];
    memset(p, 0, 22);
    uint32_t bitPos = 0;
    for (int i = 0; i < 16; i++) {
        const uint32_t v = ch[i] & 0x7FF;
        for (int b = 0; b < 11; b++, bitPos++) {
            if (v & (1u << b)) p[bitPos / 8] |= (uint8_t)(1u << (bitPos % 8));
        }
    }
    return finishFrame(buf, kCrsfTypeRcChannels, 22);
}

}  // namespace fc
