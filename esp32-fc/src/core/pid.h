// pid.h - Drehraten-PID fuer eine Achse
// Eingang: Sollrate und Istrate in deg/s
// Ausgang: Anteil am Motorbereich (z.B. 0.1 = 10 % Schubdifferenz)
#pragma once
#include "fcmath.h"

namespace fc {

struct PidGains {
    float kp = 0, ki = 0, kd = 0;
};

class RatePid {
public:
    void init(float dtermCutoffHz, float dt) { dLpf_.init(dtermCutoffHz, dt); reset(); }
    void reset() { i_ = 0; first_ = true; dLpf_.reset(0); p_ = d_ = 0; }
    void resetI() { i_ = 0; }

    // allowIntegrate=false friert den I-Anteil ein (z.B. am Boden)
    // saturated=true: Mixer war im letzten Zyklus am Anschlag -> Anti-Windup
    float update(float setpoint, float measured, const PidGains& g, float iLimit,
                 float outLimit, float dt, bool allowIntegrate, bool saturated) {
        const float err = setpoint - measured;
        p_ = g.kp * err;

        if (allowIntegrate) {
            const bool windsUp = saturated && (err * i_ > 0.0f);
            if (!windsUp) i_ += g.ki * err * dt;
            i_ = clampf(i_, -iLimit, iLimit);
        }

        // D-Anteil auf die Messung (kein "Derivative Kick" bei Stick-Spruengen)
        float dRaw = 0.0f;
        if (!first_ && dt > 0.0f) dRaw = -(measured - prevMeas_) / dt;
        first_ = false;
        prevMeas_ = measured;
        d_ = g.kd * dLpf_.apply(dRaw);

        return clampf(p_ + i_ + d_, -outLimit, outLimit);
    }

    float p() const { return p_; }
    float i() const { return i_; }
    float d() const { return d_; }

private:
    Pt1 dLpf_;
    float prevMeas_ = 0;
    bool first_ = true;
    float i_ = 0, p_ = 0, d_ = 0;
};

}  // namespace fc
