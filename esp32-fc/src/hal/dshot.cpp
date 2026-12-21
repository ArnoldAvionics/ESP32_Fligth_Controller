#include "dshot.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "Bitte Arduino-ESP32 Core 3.x verwenden (siehe platformio.ini bzw. README)"
#endif

static constexpr uint32_t kRmtHz = 20000000;  // 50 ns Aufloesung

bool DshotOutput::begin(const int pins[4], uint32_t kbit) {
    period_ = (uint16_t)((kRmtHz + kbit * 500) / (kbit * 1000));  // Ticks pro Bit (DShot300: 67)
    t1h_ = (uint16_t)(period_ * 3 / 4);                            // "1": 75 % high
    t0h_ = (uint16_t)(period_ * 3 / 8);                            // "0": 37.5 % high
    ok_ = true;
    for (int i = 0; i < 4; i++) {
        pins_[i] = pins[i];
        if (!rmtInit(pins_[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, kRmtHz)) ok_ = false;
    }
    return ok_;
}

uint16_t DshotOutput::throttleToValue(float t01) {
    if (t01 < 0) t01 = 0;
    if (t01 > 1) t01 = 1;
    return (uint16_t)(48 + t01 * 1999.0f + 0.5f);
}

void DshotOutput::encode(int ch, uint16_t value, bool telem) {
    const uint16_t packet = (uint16_t)((value << 1) | (telem ? 1 : 0));
    const uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    const uint16_t frame = (uint16_t)((packet << 4) | crc);
    for (int b = 0; b < 16; b++) {
        const bool one = frame & (0x8000 >> b);
        rmt_data_t& s = buf_[ch][b];
        s.level0 = 1;
        s.duration0 = one ? t1h_ : t0h_;
        s.level1 = 0;
        s.duration1 = period_ - s.duration0;
    }
}

void DshotOutput::write(const uint16_t value[4], uint8_t telemMask) {
    if (!ok_) return;
    for (int i = 0; i < 4; i++) {
        // Puffer erst neu beschreiben, wenn der letzte Frame raus ist (~53 us bei DShot300)
        if (!rmtTransmitCompleted(pins_[i])) continue;
        encode(i, value[i] > 2047 ? 2047 : value[i], (telemMask >> i) & 1);
        rmtWriteAsync(pins_[i], buf_[i], 16);
    }
}
