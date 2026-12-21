#include "mixer.h"

namespace fc {

// Index: M1 HR, M2 VR, M3 HL, M4 VL
static const float kRoll[4] = {-1.0f, -1.0f, +1.0f, +1.0f};   // linke Motoren rollen nach rechts
static const float kPitch[4] = {-1.0f, +1.0f, -1.0f, +1.0f};  // vordere Motoren heben die Nase
static const float kYaw[4] = {-1.0f, +1.0f, +1.0f, -1.0f};    // CCW-Propeller drehen die Nase nach rechts

MixerResult mixQuadX(float throttle, float roll, float pitch, float yaw, bool airmode, bool propsOut) {
    MixerResult r;
    const float ySign = propsOut ? -1.0f : 1.0f;
    float a[4];
    float mn = 1e9f, mx = -1e9f;
    for (int i = 0; i < 4; i++) {
        a[i] = roll * kRoll[i] + pitch * kPitch[i] + yaw * kYaw[i] * ySign;
        if (a[i] < mn) mn = a[i];
        if (a[i] > mx) mx = a[i];
    }

    // Lageanteil passt nicht in den Motorbereich -> proportional verkleinern
    const float range = mx - mn;
    if (range > 1.0f) {
        const float s = 1.0f / range;
        for (int i = 0; i < 4; i++) a[i] *= s;
        mn *= s;
        mx *= s;
        r.saturated = true;
    }

    throttle = clampf(throttle, 0.0f, 1.0f);
    float thr = throttle;
    if (airmode) {
        // Gas so verschieben, dass alle Motoren in [0,1] bleiben
        thr = clampf(throttle, -mn, 1.0f - mx);
        if (thr != throttle) r.saturated = true;
    } else {
        // Oben Platz schaffen (wichtig bei Vollgas), unten wird abgeschnitten
        if (thr + mx > 1.0f) { thr = 1.0f - mx; r.saturated = true; }
    }

    for (int i = 0; i < 4; i++) {
        float m = thr + a[i];
        if (m < 0.0f) { m = 0.0f; r.saturated = true; }
        if (m > 1.0f) { m = 1.0f; r.saturated = true; }
        r.motor[i] = m;
    }
    return r;
}

}  // namespace fc
