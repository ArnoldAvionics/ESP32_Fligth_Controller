// fcmath.h - kleine Mathe-Helfer und Filter (plattformunabhaengig)
#pragma once
#include <cmath>
#include <cstdint>

namespace fc {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg2Rad = kPi / 180.0f;
constexpr float kRad2Deg = 180.0f / kPi;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float absf(float v) { return v < 0 ? -v : v; }

struct Vec3 {
    float x = 0, y = 0, z = 0;
};

// Tiefpass 1. Ordnung (PT1), diskret
class Pt1 {
public:
    void init(float cutoffHz, float dt) {
        if (cutoffHz <= 0.0f) { k_ = 1.0f; return; }
        const float rc = 1.0f / (2.0f * kPi * cutoffHz);
        k_ = dt / (rc + dt);
    }
    float apply(float x) { y_ += k_ * (x - y_); return y_; }
    void reset(float v = 0.0f) { y_ = v; }
    float value() const { return y_; }
private:
    float k_ = 1.0f;
    float y_ = 0.0f;
};

}  // namespace fc
