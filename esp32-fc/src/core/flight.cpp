#include "flight.h"

namespace fc {

static constexpr float kArmMaxAngle = 25.0f;       // deg
static constexpr uint32_t kFailsafeMs = 250;       // ms ohne RC-Frame -> Failsafe
static constexpr float kCalMaxStd = 2.0f;          // deg/s erlaubte Streuung bei Kalibrierung
static constexpr float kRunawayErr = 350.0f;       // deg/s Summe der Regelfehler
static constexpr float kRunawayTime = 0.25f;       // s
static constexpr float kRunawayGuardTime = 2.0f;   // s Flugzeit, danach aus
static constexpr uint32_t kBeaconAfterLossUs = 5000000;

void FlightCore::begin(Settings* settings, float loopHz) {
    s_ = settings;
    loopHz_ = loopHz;
    dtNom_ = 1.0f / loopHz;
    applySettings();
    recalibrateGyro();
}

void FlightCore::applySettings() {
    for (int i = 0; i < 3; i++) {
        gLpf_[i].init(s_->gyroLpf, dtNom_);
        aLpf_[i].init(s_->accLpf, dtNom_);
        pid_[i].init(s_->dtermLpf, dtNom_);
    }
    att_.setGains(s_->mahonyKp, 0.0f);
}

void FlightCore::recalibrateGyro() {
    if (armed_) return;
    calibrated_ = false;
    calCount_ = 0;
    calSum_ = calSq_ = accSum_ = Vec3();
}

float FlightCore::rateCurve(float stick, float maxRate, float expo) {
    if (absf(stick) < 0.01f) stick = 0.0f;
    const float s = clampf(stick, -1.0f, 1.0f);
    return maxRate * (s * (1.0f - expo) + s * s * s * expo);
}

void FlightCore::disarm(DisarmReason r) {
    if (armed_) lastDisarm_ = r;
    armed_ = false;
    fsLanding_ = false;
    for (float& m : motor_) m = 0.0f;
}

void FlightCore::updateCalibration(const Vec3& g, const Vec3& a) {
    calSum_.x += g.x; calSum_.y += g.y; calSum_.z += g.z;
    calSq_.x += g.x * g.x; calSq_.y += g.y * g.y; calSq_.z += g.z * g.z;
    accSum_.x += a.x; accSum_.y += a.y; accSum_.z += a.z;
    calCount_++;

    const uint32_t needed = (uint32_t)loopHz_;  // 1 Sekunde
    if (calCount_ < needed) return;

    const float n = (float)calCount_;
    Vec3 mean{calSum_.x / n, calSum_.y / n, calSum_.z / n};
    Vec3 var{calSq_.x / n - mean.x * mean.x, calSq_.y / n - mean.y * mean.y, calSq_.z / n - mean.z * mean.z};
    const float lim = kCalMaxStd * kCalMaxStd;
    Vec3 accMean{accSum_.x / n, accSum_.y / n, accSum_.z / n};
    const float an = sqrtf(accMean.x * accMean.x + accMean.y * accMean.y + accMean.z * accMean.z);

    if (var.x > lim || var.y > lim || var.z > lim || an < 0.8f || an > 1.2f) {
        recalibrateGyro();  // bewegt -> nochmal
        return;
    }
    bias_ = mean;
    att_.initFromAccel(accMean);
    gLpf_[0].reset(0); gLpf_[1].reset(0); gLpf_[2].reset(0);
    aLpf_[0].reset(accMean.x); aLpf_[1].reset(accMean.y); aLpf_[2].reset(accMean.z);
    accF_ = accMean;
    calibrated_ = true;
}

void FlightCore::update(const Vec3& gyroDps, const Vec3& accG, bool imuOk, const RcCommand& rcIn, float dt) {
    RcCommand rc = rcIn;  // Kopie: wird in der Failsafe-Sinkstufe ueberschrieben
    dt = clampf(dt, 0.0002f, 0.005f);
    timeUs_ += (uint64_t)(dt * 1e6f);

    // ---------- IMU-Zustand ----------
    if (!imuOk) {
        imuFailCount_++;
        if (armed_ && imuFailCount_ > 20) disarm(DisarmReason::ImuFail);  // 20 ms ohne IMU
    } else {
        imuFailCount_ = 0;
    }

    // ---------- Funk / Schalter ----------
    const bool linkOk = rc.ageMs < kFailsafeMs;
    if (linkOk) {
        everHadLink_ = true;
        linkLostSinceUs_ = 0;
    } else {
        if (linkLostSinceUs_ == 0) linkLostSinceUs_ = timeUs_;
        // Nach einem Funkverlust muss der Arm-Schalter erst wieder AUS gesehen werden.
        // Sonst wuerde ein waehrend des Verlusts umgelegter Schalter bei Rueckkehr sofort armen.
        armSwitchSeenOff_ = false;
    }
    failsafe_ = !linkOk && everHadLink_;
    if (armed_ && !linkOk && !fsLanding_) {
        if (s_->fsThrottle > 0.0f && hasTakenOff_) {
            fsLanding_ = true;  // waagerecht sinken, Motoren spaeter aus
            fsTimer_ = 0.0f;
        } else {
            disarm(DisarmReason::Failsafe);  // am Boden oder Sinkstufe aus: sofort aus
        }
    }
    if (linkOk) fsLanding_ = false;  // Funk zurueck: Pilot hat wieder die Kontrolle

    const bool sw = rc.aux[0] > 0.3f;
    if (linkOk) {
        if (!sw) { armSwitchSeenOff_ = true; runawayLatched_ = false; }
        if (armed_ && !sw) disarm(DisarmReason::Switch);
        mode_ = rc.aux[1] > 0.3f ? FlightMode::Acro : FlightMode::Angle;
    }
    if (cliBlock_ && armed_) disarm(DisarmReason::Cli);

    // ---------- Kalibrierung ----------
    if (!calibrated_) {
        if (imuOk) updateCalibration(gyroDps, accG);
        blockers_ = kBlkCalibrating | (linkOk ? 0u : (uint32_t)kBlkNoRx);
        if (linkOk) prevArmSwitch_ = sw;
        for (float& m : motor_) m = 0.0f;
        beacon_ = false;
        return;
    }

    // ---------- Filter + Lageschaetzung ----------
    if (imuOk) {
        gyroF_.x = gLpf_[0].apply(gyroDps.x - bias_.x);
        gyroF_.y = gLpf_[1].apply(gyroDps.y - bias_.y);
        gyroF_.z = gLpf_[2].apply(gyroDps.z - bias_.z);
        accF_.x = aLpf_[0].apply(accG.x);
        accF_.y = aLpf_[1].apply(accG.y);
        accF_.z = aLpf_[2].apply(accG.z);
        Vec3 gRad{gyroF_.x * kDeg2Rad, gyroF_.y * kDeg2Rad, gyroF_.z * kDeg2Rad};
        att_.update(gRad, accF_, dt);
    }

    // Waagerecht-Kalibrierung (Trimmung), 0.5 s mitteln
    if (accCalActive_ && !armed_) {
        accCalSum_.x += accF_.x; accCalSum_.y += accF_.y; accCalSum_.z += accF_.z;
        if (++accCalCount_ >= (uint32_t)(loopHz_ / 2)) {
            Vec3 m{accCalSum_.x / accCalCount_, accCalSum_.y / accCalCount_, accCalSum_.z / accCalCount_};
            float r, p;
            Mahony::anglesFromAccel(m, r, p);
            s_->trimRoll = r;
            s_->trimPitch = p;
            accCalActive_ = false;
        }
    }

    const float roll = att_.rollDeg() - s_->trimRoll;
    const float pitch = att_.pitchDeg() - s_->trimPitch;

    // ---------- Arming ----------
    uint32_t b = 0;
    if (!linkOk) b |= kBlkNoRx;
    if (rc.throttle > 0.05f) b |= kBlkThrottle;
    if (!armSwitchSeenOff_) b |= kBlkSwitch;
    if (absf(roll) > kArmMaxAngle || absf(pitch) > kArmMaxAngle) b |= kBlkAngle;
    if (imuFailCount_ > 0) b |= kBlkImu;
    if (cliBlock_ || accCalActive_) b |= kBlkCli;
    if (runawayLatched_) b |= kBlkRunaway;
    blockers_ = b;

    if (!armed_ && linkOk && sw && !prevArmSwitch_ && b == 0) {
        armed_ = true;
        lastDisarm_ = DisarmReason::None;
        for (auto& p : pid_) p.reset();
        airmodeActive_ = false;
        hasTakenOff_ = false;
        fsLanding_ = false;
        lastSaturated_ = false;
        runawayTimer_ = 0;
        flyingTimer_ = 0;
    }
    if (linkOk) prevArmSwitch_ = sw;

    if (!armed_) {
        for (float& m : motor_) m = 0.0f;
        const bool lostLong = failsafe_ && linkLostSinceUs_ != 0 && (timeUs_ - linkLostSinceUs_) > kBeaconAfterLossUs;
        beacon_ = lostLong || (linkOk && rc.aux[2] > 0.3f);
        pidOut_[0] = pidOut_[1] = pidOut_[2] = 0;
        return;
    }
    beacon_ = false;

    // ---------- Failsafe-Sinkstufe ----------
    if (fsLanding_) {
        fsTimer_ += dt;
        if (fsTimer_ >= s_->fsTime) {
            disarm(DisarmReason::Failsafe);
            pidOut_[0] = pidOut_[1] = pidOut_[2] = 0;
            return;
        }
        mode_ = FlightMode::Angle;
        rc.roll = rc.pitch = rc.yaw = 0.0f;
        rc.throttle = s_->fsThrottle;
    }

    // ---------- Sollwerte ----------
    const float thr = clampf(rc.throttle, 0.0f, 1.0f) * s_->thrMax;
    if (thr > 0.25f && !hasTakenOff_) { hasTakenOff_ = true; if (hoverEst_ <= 0.0f) hoverEst_ = rc.throttle; }
    if (hasTakenOff_ && !fsLanding_) hoverEst_ += (clampf(rc.throttle, 0.0f, 1.0f) - hoverEst_) * dt / 3.0f;
    airmodeActive_ = hasTakenOff_ && s_->airmode > 0.5f;
    const bool lowThrottle = thr < 0.05f;
    // Nur vor dem ersten Abheben (am Boden) wird bei Gas unten gar nicht geregelt.
    // Im Flug bleibt die Lageregelung auch bei Gas 0 aktiv (sonst kippt der Quad beim Gas-Wegnehmen).
    const bool onGround = lowThrottle && !hasTakenOff_;

    if (mode_ == FlightMode::Angle) {
        const float rollSp = clampf(rc.roll, -1, 1) * s_->maxAngle;
        const float pitchSp = -clampf(rc.pitch, -1, 1) * s_->maxAngle;  // Stick vor = Nase runter
        rateSp_.x = clampf(s_->angleKp * (rollSp - roll), -s_->angleRateMax, s_->angleRateMax);
        rateSp_.y = clampf(s_->angleKp * (pitchSp - pitch), -s_->angleRateMax, s_->angleRateMax);
    } else {
        rateSp_.x = rateCurve(rc.roll, s_->rateRoll, s_->expoRP);
        rateSp_.y = -rateCurve(rc.pitch, s_->ratePitch, s_->expoRP);
    }
    rateSp_.z = rateCurve(rc.yaw, s_->rateYaw, s_->expoYaw);

    // ---------- PID ----------
    const PidGains gr{s_->rollKp, s_->rollKi, s_->rollKd};
    const PidGains gp{s_->pitchKp, s_->pitchKi, s_->pitchKd};
    const PidGains gy{s_->yawKp, s_->yawKi, s_->yawKd};
    // I-Anteil: mit Airmode immer, ohne Airmode bei Gas unten eingefroren
    const bool allowI = !lowThrottle || airmodeActive_;
    pidOut_[0] = pid_[0].update(rateSp_.x, gyroF_.x, gr, s_->iLimit, s_->pidLimit, dt, allowI, lastSaturated_);
    pidOut_[1] = pid_[1].update(rateSp_.y, gyroF_.y, gp, s_->iLimit, s_->pidLimit, dt, allowI, lastSaturated_);
    pidOut_[2] = pid_[2].update(rateSp_.z, gyroF_.z, gy, s_->iLimit, s_->yawLimit, dt, allowI, lastSaturated_);
    if (onGround) {
        // am Boden mit Gas unten: nicht regeln, I-Anteil leeren
        for (auto& p : pid_) p.resetI();
        pidOut_[0] = pidOut_[1] = pidOut_[2] = 0;
    }

    // ---------- Mixer ----------
    const MixerResult mr = mixQuadX(thr, pidOut_[0], pidOut_[1], pidOut_[2], airmodeActive_, s_->propsOut > 0.5f);
    lastSaturated_ = mr.saturated;
    for (int i = 0; i < 4; i++) motor_[i] = mr.motor[i];

    // ---------- Runaway-Schutz (falsche Motorreihenfolge/Drehrichtung) ----------
    if (thr > 0.25f) flyingTimer_ += dt;
    if (flyingTimer_ < kRunawayGuardTime && thr > 0.1f) {
        const float errSum = absf(rateSp_.x - gyroF_.x) + absf(rateSp_.y - gyroF_.y) + absf(rateSp_.z - gyroF_.z);
        if (errSum > kRunawayErr && mr.saturated) runawayTimer_ += dt;
        else runawayTimer_ = runawayTimer_ > dt ? runawayTimer_ - dt : 0.0f;
        if (runawayTimer_ > kRunawayTime) {
            disarm(DisarmReason::Runaway);
            runawayLatched_ = true;
        }
    }
}

}  // namespace fc
