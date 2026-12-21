// dshot.h - DShot-Ausgabe fuer 4 Motoren ueber das RMT-Peripheral des ESP32
// Benoetigt Arduino-ESP32 Core 3.x (ESP-IDF 5).
#pragma once
#include <Arduino.h>

class DshotOutput {
public:
    bool begin(const int pins[4], uint32_t kbit);
    // value: 0 = Stopp, 1..47 = Befehle, 48..2047 = Gas
    // telemMask: Bit i = Telemetrie-Bit fuer Motor i (noetig fuer DShot-Befehle 7..21)
    void write(const uint16_t value[4], uint8_t telemMask = 0);
    // 0..1 -> 48..2047
    static uint16_t throttleToValue(float t01);

    // DShot-Befehle (nur bei stehenden Motoren!)
    static constexpr uint16_t CMD_BEACON1 = 1;
    static constexpr uint16_t CMD_SPIN_DIR_1 = 7;   // "normal"
    static constexpr uint16_t CMD_SPIN_DIR_2 = 8;   // "umgekehrt"
    static constexpr uint16_t CMD_SAVE = 12;

private:
    void encode(int ch, uint16_t value, bool telem);
    int pins_[4] = {-1, -1, -1, -1};
    rmt_data_t buf_[4][16];
    uint16_t period_ = 67, t1h_ = 50, t0h_ = 25;
    bool ok_ = false;
};
