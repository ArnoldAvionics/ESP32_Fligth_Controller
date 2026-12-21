// settings.h - alle zur Laufzeit einstellbaren Parameter (per CLI, im Flash gespeichert)
#pragma once
#include <cstddef>
#include <cstdint>

namespace fc {

constexpr uint32_t kSettingsMagic = 0x46433031;  // "FC01"
constexpr uint32_t kSettingsVersion = 4;

struct Settings {
    uint32_t magic;
    uint32_t version;

    // Drehraten-PID (Ausgang = Anteil am Motorbereich je deg/s)
    float rollKp, rollKi, rollKd;
    float pitchKp, pitchKi, pitchKd;
    float yawKp, yawKi, yawKd;
    float iLimit;       // max. I-Anteil
    float pidLimit;     // max. Ausgang Roll/Pitch
    float yawLimit;     // max. Ausgang Yaw

    // Angle-Modus
    float angleKp;      // deg/s Sollrate je deg Winkelfehler
    float maxAngle;     // deg bei Vollausschlag
    float angleRateMax; // deg/s Begrenzung im Angle-Modus

    // Acro-Raten
    float rateRoll, ratePitch, rateYaw;  // deg/s bei Vollausschlag
    float expoRP, expoYaw;               // 0..1

    // Filter
    float gyroLpf;      // Hz
    float dtermLpf;     // Hz
    float accLpf;       // Hz
    float mahonyKp;

    // Motoren / Gas
    float motorIdle;    // 0..1 Leerlauf im armed-Zustand (z.B. 0.055 = 5.5 %)
    float thrMax;       // 0..1 Gasbegrenzung
    float propsOut;     // 0 = props in (Standard), 1 = props out
    float airmode;      // 1 = an

    // Failsafe (Funkverlust im Flug)
    float fsThrottle;   // 0 = Motoren sofort aus (Standard). >0: waagerecht mit diesem Gas sinken ...
    float fsTime;       // ... fuer fsTime Sekunden, danach Motoren aus

    // Kalibrierung / Ausrichtung
    float trimRoll, trimPitch;  // deg, per "acccal"
    float imuAlign;             // 0..3 = 0/90/180/270 Grad im Uhrzeigersinn, +4 = Kopfueber

    // Akku
    float vbatScale;    // Spannungsteiler-Faktor (100k/10k -> 11)
    float vbatWarnCell; // V pro Zelle
};

Settings defaultSettings();

struct ParamInfo {
    const char* name;
    size_t offset;
};
// Liste der per CLI einstellbaren Werte (alle float)
const ParamInfo* paramTable(size_t& count);
float* paramPtr(Settings& s, const char* name);

}  // namespace fc
