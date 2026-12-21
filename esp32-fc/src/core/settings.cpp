#include "settings.h"

#include <cstring>

namespace fc {

Settings defaultSettings() {
    Settings s;
    memset(&s, 0, sizeof(s));
    s.magic = kSettingsMagic;
    s.version = kSettingsVersion;

    // Startwerte fuer 5"-Quad, 2207 2400KV, 4S, ca. 500 g (in der Simulation geprueft)
    s.rollKp = 0.0012f;  s.rollKi = 0.0060f; s.rollKd = 0.000020f;
    s.pitchKp = 0.0013f; s.pitchKi = 0.0066f; s.pitchKd = 0.000022f;
    s.yawKp = 0.0040f;   s.yawKi = 0.0060f;  s.yawKd = 0.0f;
    s.iLimit = 0.25f;
    s.pidLimit = 0.5f;
    s.yawLimit = 0.3f;

    s.angleKp = 6.0f;
    s.maxAngle = 45.0f;
    s.angleRateMax = 300.0f;

    s.rateRoll = 500.0f;
    s.ratePitch = 500.0f;
    s.rateYaw = 350.0f;
    s.expoRP = 0.3f;
    s.expoYaw = 0.2f;

    s.gyroLpf = 90.0f;
    s.dtermLpf = 70.0f;
    s.accLpf = 15.0f;
    s.mahonyKp = 0.25f;

    s.motorIdle = 0.055f;
    s.thrMax = 1.0f;
    s.propsOut = 0.0f;
    s.airmode = 1.0f;

    s.fsThrottle = 0.0f;  // aus: bei Funkverlust sofort Motoren aus
    s.fsTime = 3.0f;

    s.trimRoll = 0.0f;
    s.trimPitch = 0.0f;
    s.imuAlign = 0.0f;

    // 100k / 10k Teiler: (100+10)/10 = 11. Bei 4S voll (16.8 V) liegen 1.53 V am ADC,
    // weit im linearen Bereich des ESP32-ADC (bis ca. 2.45 V bei 11 dB Daempfung).
    s.vbatScale = 11.0f;
    s.vbatWarnCell = 3.5f;
    return s;
}

#define P(field) {#field, offsetof(Settings, field)}
static const ParamInfo kParams[] = {
    P(rollKp), P(rollKi), P(rollKd), P(pitchKp), P(pitchKi), P(pitchKd), P(yawKp), P(yawKi), P(yawKd),
    P(iLimit), P(pidLimit), P(yawLimit), P(angleKp), P(maxAngle), P(angleRateMax), P(rateRoll),
    P(ratePitch), P(rateYaw), P(expoRP), P(expoYaw), P(gyroLpf), P(dtermLpf), P(accLpf), P(mahonyKp),
    P(motorIdle), P(thrMax), P(propsOut), P(airmode), P(fsThrottle), P(fsTime), P(trimRoll), P(trimPitch), P(imuAlign),
    P(vbatScale), P(vbatWarnCell),
};
#undef P

const ParamInfo* paramTable(size_t& count) {
    count = sizeof(kParams) / sizeof(kParams[0]);
    return kParams;
}

float* paramPtr(Settings& s, const char* name) {
    size_t n;
    const ParamInfo* t = paramTable(n);
    for (size_t i = 0; i < n; i++) {
        if (strcmp(t[i].name, name) == 0) return reinterpret_cast<float*>(reinterpret_cast<uint8_t*>(&s) + t[i].offset);
    }
    return nullptr;
}

}  // namespace fc
