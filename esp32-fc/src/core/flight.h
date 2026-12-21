// flight.h - Herz des Flight Controllers (plattformunabhaengig, auf dem PC testbar)
//
// Pro Regelzyklus: Gyro/Accel + Funkbefehle rein -> Motorwerte raus.
// Enthaelt: Gyro-Kalibrierung, Lageschaetzung, Angle/Acro, PID, Mixer,
//           Arming-Logik, Failsafe, Runaway-Erkennung.
#pragma once
#include <cstdint>

#include "attitude.h"
#include "fcmath.h"
#include "mixer.h"
#include "pid.h"
#include "settings.h"

namespace fc {

enum class FlightMode : uint8_t { Angle = 0, Acro = 1 };

// Gruende, warum nicht gearmt werden kann (Bitmaske)
enum ArmBlock : uint32_t {
    kBlkCalibrating = 1u << 0,  // Gyro wird kalibriert (nicht bewegen!)
    kBlkNoRx = 1u << 1,         // kein Funksignal
    kBlkThrottle = 1u << 2,     // Gas nicht unten
    kBlkSwitch = 1u << 3,       // Arm-Schalter muss erst einmal AUS gewesen sein
    kBlkAngle = 1u << 4,        // zu schraeg (> 25 Grad)
    kBlkImu = 1u << 5,          // IMU-Fehler
    kBlkCli = 1u << 6,          // CLI-Motortest aktiv
    kBlkRunaway = 1u << 7,      // Runaway erkannt -> Neustart des Arm-Schalters noetig
};

enum class DisarmReason : uint8_t { None, Switch, Failsafe, ImuFail, Runaway, Cli };

struct RcCommand {
    float roll = 0, pitch = 0, yaw = 0;  // -1..+1 (rechts / vorne / rechts positiv)
    float throttle = 0;                  // 0..1
    float aux[4] = {-1, -1, -1, -1};     // -1..+1
    uint32_t ageMs = 0xFFFFFFFF;         // Alter des letzten gueltigen RC-Frames
};

class FlightCore {
public:
    void begin(Settings* settings, float loopHz);
    // Neu-Initialisierung der Filter nach Parameteraenderung
    void applySettings();

    // gyroDps: Gyro im Koerpersystem (deg/s, noch MIT Offset)
    // accG:    Beschleunigung im Koerpersystem (g)
    void update(const Vec3& gyroDps, const Vec3& accG, bool imuOk, const RcCommand& rc, float dt);

    bool armed() const { return armed_; }
    const float* motors() const { return motor_; }  // 0..1 (nur gueltig wenn armed)
    float motorIdle() const { return s_->motorIdle; }

    bool calibrated() const { return calibrated_; }
    uint32_t armBlockers() const { return blockers_; }
    DisarmReason lastDisarm() const { return lastDisarm_; }
    FlightMode mode() const { return mode_; }
    bool failsafe() const { return failsafe_; }
    bool failsafeLanding() const { return fsLanding_; }  // armed, Funk weg, sinkt waagerecht
    // Geschaetztes Schwebegas (Gas-Stick 0..1, gleitender Mittelwert im Flug). Hilft beim Einstellen von fsThrottle.
    float hoverThrottleEstimate() const { return hoverEst_; }
    bool airmodeActive() const { return airmodeActive_; }
    bool beaconWanted() const { return beacon_; }

    float rollDeg() const { return att_.rollDeg(); }
    float pitchDeg() const { return att_.pitchDeg(); }
    float yawDeg() const { return att_.yawDeg(); }
    const Mahony& attitude() const { return att_; }
    Vec3 gyroFiltered() const { return gyroF_; }
    Vec3 gyroBias() const { return bias_; }
    Vec3 rateSetpoint() const { return rateSp_; }
    float pidSum(int axis) const { return pidOut_[axis]; }

    void setCliBlock(bool b) { cliBlock_ = b; }
    void forceDisarm(DisarmReason r) { disarm(r); }
    // Waagerecht-Kalibrierung starten; true wenn fertig (Ergebnis in settings->trim*)
    void startAccCalibration() { accCalCount_ = 0; accCalSum_ = Vec3(); accCalActive_ = true; }
    bool accCalibrationActive() const { return accCalActive_; }
    // Gyro-Kalibrierung neu starten
    void recalibrateGyro();

    static float rateCurve(float stick, float maxRate, float expo);

private:
    void disarm(DisarmReason r);
    void updateCalibration(const Vec3& g, const Vec3& a);

    Settings* s_ = nullptr;
    float loopHz_ = 1000.0f;
    float dtNom_ = 0.001f;

    // Kalibrierung
    bool calibrated_ = false;
    uint32_t calCount_ = 0;
    Vec3 calSum_, calSq_, accSum_;
    Vec3 bias_;
    bool accCalActive_ = false;
    uint32_t accCalCount_ = 0;
    Vec3 accCalSum_;

    // Filter / Schaetzung
    Pt1 gLpf_[3], aLpf_[3];
    Vec3 gyroF_, accF_;
    Mahony att_;
    RatePid pid_[3];
    Vec3 rateSp_;
    float pidOut_[3] = {0, 0, 0};

    // Zustand
    bool armed_ = false;
    bool armSwitchSeenOff_ = false;
    bool prevArmSwitch_ = false;
    bool failsafe_ = false;
    bool everHadLink_ = false;
    bool cliBlock_ = false;
    bool runawayLatched_ = false;
    bool hasTakenOff_ = false;   // seit dem Armen einmal Gas > 25 % gegeben
    bool airmodeActive_ = false;
    bool fsLanding_ = false;
    bool lastSaturated_ = false;
    bool beacon_ = false;
    uint32_t blockers_ = kBlkCalibrating;
    DisarmReason lastDisarm_ = DisarmReason::None;
    FlightMode mode_ = FlightMode::Angle;
    float motor_[4] = {0, 0, 0, 0};

    uint64_t timeUs_ = 0;
    uint64_t linkLostSinceUs_ = 0;
    float runawayTimer_ = 0;     // s
    float flyingTimer_ = 0;      // s mit Gas > 25 %
    float fsTimer_ = 0;          // s in der Failsafe-Sinkstufe
    float hoverEst_ = 0;         // Gas-Stick im Mittel (Zeitkonstante 3 s), bleibt nach Disarm erhalten
    uint32_t imuFailCount_ = 0;
};

}  // namespace fc
