#include "attitude.h"

namespace fc {

void Mahony::anglesFromAccel(const Vec3& a, float& rollDeg, float& pitchDeg) {
    // gemessene "unten"-Richtung = -a
    const float n = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    if (n < 1e-6f) { rollDeg = pitchDeg = 0; return; }
    rollDeg = atan2f(-a.y, -a.z) * kRad2Deg;
    pitchDeg = asinf(clampf(a.x / n, -1.0f, 1.0f)) * kRad2Deg;
}

void Mahony::initFromAccel(const Vec3& accG) {
    float r, p;
    anglesFromAccel(accG, r, p);
    const float cr = cosf(r * kDeg2Rad * 0.5f), sr = sinf(r * kDeg2Rad * 0.5f);
    const float cp = cosf(p * kDeg2Rad * 0.5f), sp = sinf(p * kDeg2Rad * 0.5f);
    // ZYX mit yaw = 0
    q0_ = cr * cp;
    q1_ = sr * cp;
    q2_ = cr * sp;
    q3_ = -sr * sp;
    ix_ = iy_ = iz_ = 0;
    computeEuler();
}

void Mahony::update(const Vec3& g, const Vec3& a, float dt) {
    float gx = g.x, gy = g.y, gz = g.z;

    const float n = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    // Beschleunigung nur nutzen, wenn sie nahe 1 g liegt (sonst beschleunigt der Quad gerade).
    // Gewicht faellt linear von 1 (bei 1 g) auf 0 (bei +-15 %), ebenso bei schnellen Drehungen.
    const float rate = sqrtf(gx * gx + gy * gy + gz * gz);  // rad/s
    float w = 1.0f - absf(n - 1.0f) / 0.15f;
    w *= clampf(1.0f - (rate - 1.0f) / 2.5f, 0.0f, 1.0f);  // ab ~60 deg/s weniger, ab ~200 deg/s aus
    if (w > 0.0f && n > 1e-3f) {
        const float dx = -a.x / n, dy = -a.y / n, dz = -a.z / n;      // gemessen: unten
        const float vx = 2.0f * (q1_ * q3_ - q0_ * q2_);              // geschaetzt: unten
        const float vy = 2.0f * (q0_ * q1_ + q2_ * q3_);
        const float vz = q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_;
        const float ex = dy * vz - dz * vy;
        const float ey = dz * vx - dx * vz;
        const float ez = dx * vy - dy * vx;
        if (ki_ > 0.0f) {
            ix_ += ki_ * ex * dt;
            iy_ += ki_ * ey * dt;
            iz_ += ki_ * ez * dt;
        }
        const float k = kp_ * w;
        gx += k * ex + ix_;
        gy += k * ey + iy_;
        gz += k * ez + iz_;
    }

    const float h = 0.5f * dt;
    const float qa = q0_, qb = q1_, qc = q2_;
    q0_ += (-qb * gx - qc * gy - q3_ * gz) * h;
    q1_ += (qa * gx + qc * gz - q3_ * gy) * h;
    q2_ += (qa * gy - qb * gz + q3_ * gx) * h;
    q3_ += (qa * gz + qb * gy - qc * gx) * h;

    const float qn = sqrtf(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
    if (qn > 1e-6f) {
        q0_ /= qn; q1_ /= qn; q2_ /= qn; q3_ /= qn;
    } else {
        q0_ = 1; q1_ = q2_ = q3_ = 0;
    }
    computeEuler();
}

void Mahony::computeEuler() {
    roll_ = atan2f(2.0f * (q0_ * q1_ + q2_ * q3_), q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_);
    pitch_ = asinf(clampf(2.0f * (q0_ * q2_ - q1_ * q3_), -1.0f, 1.0f));
    yaw_ = atan2f(2.0f * (q0_ * q3_ + q1_ * q2_), q0_ * q0_ + q1_ * q1_ - q2_ * q2_ - q3_ * q3_);
}

}  // namespace fc
