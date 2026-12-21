// crsf.h - CRSF-Protokoll (ExpressLRS / TBS Crossfire) ueber UART
// Empfang: RC-Kanaele (0x16) und Link-Statistik (0x14)
// Senden: Telemetrie Akku (0x08), Lage (0x1E), Flugmodus (0x21)
#pragma once
#include <cstddef>
#include <cstdint>

namespace fc {

constexpr uint32_t kCrsfBaud = 420000;
constexpr uint8_t kCrsfAddrFc = 0xC8;

constexpr uint8_t kCrsfTypeBattery = 0x08;
constexpr uint8_t kCrsfTypeLinkStats = 0x14;
constexpr uint8_t kCrsfTypeRcChannels = 0x16;
constexpr uint8_t kCrsfTypeAttitude = 0x1E;
constexpr uint8_t kCrsfTypeFlightMode = 0x21;

constexpr uint16_t kCrsfChMin = 172;   // entspricht 988 us
constexpr uint16_t kCrsfChMid = 992;   // entspricht 1500 us
constexpr uint16_t kCrsfChMax = 1811;  // entspricht 2012 us

struct CrsfLinkStats {
    uint8_t uplinkRssi1 = 0, uplinkRssi2 = 0, uplinkLq = 0;
    int8_t uplinkSnr = 0;
    uint8_t activeAntenna = 0, rfMode = 0, txPower = 0;
    uint8_t downlinkRssi = 0, downlinkLq = 0;
    int8_t downlinkSnr = 0;
};

uint8_t crsfCrc8(const uint8_t* data, size_t len);

class CrsfParser {
public:
    // Ein Byte vom UART verarbeiten. nowUs = Zeitstempel in Mikrosekunden.
    // Rueckgabe true, wenn ein gueltiger RC-Kanal-Frame fertig ist.
    bool feed(uint8_t b, uint32_t nowUs);

    const uint16_t* channels() const { return ch_; }
    const CrsfLinkStats& link() const { return link_; }
    bool hasLinkStats() const { return hasLink_; }
    uint32_t lastRcUs() const { return lastRcUs_; }
    bool everReceived() const { return rcFrames_ > 0; }
    uint32_t rcFrames() const { return rcFrames_; }
    uint32_t crcErrors() const { return crcErrors_; }

    // Kanalwert -> -1..+1 bzw. 0..1
    static float toSigned(uint16_t v);
    static float toUnit(uint16_t v);

private:
    void handleFrame();
    uint8_t buf_[64];
    uint8_t pos_ = 0;
    uint32_t lastByteUs_ = 0;
    uint16_t ch_[16] = {};
    CrsfLinkStats link_;
    bool hasLink_ = false;
    uint32_t lastRcUs_ = 0;
    uint32_t rcFrames_ = 0;
    uint32_t crcErrors_ = 0;
    uint32_t frameStartUs_ = 0;
    bool rcReady_ = false;
};

// Telemetrie-Frames bauen. buf muss >= 64 Byte sein. Rueckgabe: Laenge.
size_t crsfBuildBattery(uint8_t* buf, float volts, float amps, uint32_t mahUsed, uint8_t percent);
size_t crsfBuildAttitude(uint8_t* buf, float pitchRad, float rollRad, float yawRad);
size_t crsfBuildFlightMode(uint8_t* buf, const char* mode);
// RC-Frame bauen (nur fuer Tests / Simulation)
size_t crsfBuildRcChannels(uint8_t* buf, const uint16_t ch[16]);

}  // namespace fc
