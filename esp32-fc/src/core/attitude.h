// attitude.h - Lageschaetzung (Mahony-Filter, Quaternion)
//
// Koordinaten: Koerperfeste Achsen x = vorne, y = rechts, z = unten.
//   Roll  > 0 : rechte Seite nach unten
//   Pitch > 0 : Nase nach oben
//   Yaw   > 0 : Nase nach rechts
// Beschleunigungssensor liefert die spezifische Kraft in g
// (in Ruhe, waagerecht: (0, 0, -1)).
#pragma once
#include "fcmath.h"

namespace fc {

class Mahony {
public:
    void setGains(float kp, float ki) { kp_ = kp; ki_ = ki; }
    // Roll/Pitch direkt aus einer (gemittelten) Beschleunigungsmessung setzen
    void initFromAccel(const Vec3& accG);
    // gyroRad in rad/s, accG in g, dt in s
    void update(const Vec3& gyroRad, const Vec3& accG, float dt);

    float rollDeg() const { return roll_ * kRad2Deg; }
    float pitchDeg() const { return pitch_ * kRad2Deg; }
    float yawDeg() const { return yaw_ * kRad2Deg; }
    float rollRad() const { return roll_; }
    float pitchRad() const { return pitch_; }
    float yawRad() const { return yaw_; }

    // Winkel aus einem Beschleunigungsvektor (nur in Ruhe sinnvoll)
    static void anglesFromAccel(const Vec3& accG, float& rollDeg, float& pitchDeg);

private:
    void computeEuler();
    float q0_ = 1, q1_ = 0, q2_ = 0, q3_ = 0;
    float ix_ = 0, iy_ = 0, iz_ = 0;
    float kp_ = 0.5f, ki_ = 0.0f;
    float roll_ = 0, pitch_ = 0, yaw_ = 0;
};

}  // namespace fc
