// sim.cpp - Closed-Loop-Simulation: der echte FlightCore fliegt ein physikalisches Quad-Modell.
//
// Modell: Starrkoerper 6DOF, 4 Motoren mit PT1-Verzoegerung, Schub ~ Drehzahl^2,
//         Yaw-Reaktionsmoment, Luftwiderstand, Bodenkontakt.
// Sensor: Gyro/Accel mit Rauschen + motordrehzahlabhaengiger Vibration,
//         MPU6050-DLPF (~98 Hz) als 2x PT1, Abtastung 1 kHz.
// Funk:   CRSF-Frames mit 250 Hz durch den echten Parser.
//
// Aufruf: ./sim [csv-datei]       -> Hauptszenario + Robustheitstests
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "core/crsf.h"
#include "core/flight.h"
#include "core/settings.h"

using namespace fc;

struct QuadParams {
    double m = 0.50;                          // kg (5"-Quad mit 4S 1300)
    double Ixx = 1.4e-3, Iyy = 1.6e-3, Izz = 2.6e-3;
    double a = 0.0884;                        // m, Motorversatz x/y (250 mm Diagonale)
    double Tmax = 9.5;                        // N pro Motor bei Vollgas (2207 2400KV, 4S, 5")
    double tauMotor = 0.030;                  // s
    double kq = 0.012;                        // m, Yaw-Moment / Schub
    double dragH = 0.20;                      // N/(m/s) Rotorwiderstand horizontal
    double dragV = 0.10;                      // N/(m/s) vertikal
    double dragQ = 0.006;                     // N/(m/s)^2 Rumpf
    double rotDamp = 3e-4;                    // Nm/(rad/s)
    double vibGyro = 25.0;                    // deg/s Vibrationsamplitude bei Vollgas
    double vibAcc = 0.6;                      // g
    double gyroNoise = 0.3;                   // deg/s
    double windTorque = 0.004;                // Nm Stoerungen (Wind/Unwucht)
    int motorSwap = -1;                       // Testfehler: Motor i und i+1 vertauscht
};

struct Pt1d {
    double k = 1, y = 0;
    void init(double fc, double dt) { double rc = 1.0 / (2 * M_PI * fc); k = dt / (rc + dt); }
    double apply(double x) { y += k * (x - y); return y; }
};

class Quad {
public:
    QuadParams p;
    double pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
    double q[4] = {1, 0, 0, 0};
    double w[3] = {0, 0, 0};     // rad/s, Koerper
    double spd[4] = {0, 0, 0, 0};
    bool onGround = true;
    bool crashed = false;
    double fBody[3] = {0, 0, -9.81};  // spezifische Kraft (m/s^2), Koerper

    // Motorposition (x vorne, y rechts) und Drehsinn (+1 = CCW von oben)
    const double mx[4] = {-1, +1, -1, +1};
    const double my[4] = {+1, +1, -1, -1};
    const double dir[4] = {-1, +1, +1, -1};  // props in: M1 CW, M2 CCW, M3 CCW, M4 CW

    void R(double r[3][3]) const {
        const double a = q[0], b = q[1], c = q[2], d = q[3];
        r[0][0] = a*a+b*b-c*c-d*d; r[0][1] = 2*(b*c-a*d);     r[0][2] = 2*(b*d+a*c);
        r[1][0] = 2*(b*c+a*d);     r[1][1] = a*a-b*b+c*c-d*d; r[1][2] = 2*(c*d-a*b);
        r[2][0] = 2*(b*d-a*c);     r[2][1] = 2*(c*d+a*b);     r[2][2] = a*a-b*b-c*c+d*d;
    }
    double rollDeg() const { return atan2(2*(q[0]*q[1]+q[2]*q[3]), q[0]*q[0]-q[1]*q[1]-q[2]*q[2]+q[3]*q[3]) * 180 / M_PI; }
    double pitchDeg() const { return asin(std::max(-1.0, std::min(1.0, 2*(q[0]*q[2]-q[1]*q[3])))) * 180 / M_PI; }
    double tiltDeg() const { double r[3][3]; R(r); return acos(std::max(-1.0, std::min(1.0, r[2][2]))) * 180 / M_PI; }

    // cmd[i] = ESC-Gas 0..1 (inkl. Leerlauf), dt in s, dist = Stoermoment
    void step(const double cmdIn[4], double dt, const double dist[3]) {
        double cmd[4];
        for (int i = 0; i < 4; i++) cmd[i] = cmdIn[i];
        if (p.motorSwap >= 0) std::swap(cmd[p.motorSwap], cmd[(p.motorSwap + 1) % 4]);

        double T[4], Tsum = 0, tau[3] = {0, 0, 0};
        for (int i = 0; i < 4; i++) {
            spd[i] += (cmd[i] - spd[i]) * (dt / p.tauMotor);
            T[i] = p.Tmax * spd[i] * spd[i];
            Tsum += T[i];
            tau[0] += -my[i] * p.a * T[i];
            tau[1] += mx[i] * p.a * T[i];
            tau[2] += dir[i] * p.kq * T[i];
        }
        for (int k = 0; k < 3; k++) tau[k] += dist[k] - p.rotDamp * w[k];

        double r[3][3];
        R(r);
        // Kraefte in Welt (NED)
        double F[3];
        const double vabs = sqrt(vel[0]*vel[0] + vel[1]*vel[1] + vel[2]*vel[2]);
        for (int k = 0; k < 3; k++) F[k] = r[k][2] * (-Tsum) - (k < 2 ? p.dragH : p.dragV) * vel[k] - p.dragQ * vabs * vel[k];
        F[2] += p.m * 9.81;

        if (onGround) {
            if (F[2] < 0) onGround = false;  // hebt ab
        }
        if (onGround) {
            for (int k = 0; k < 3; k++) vel[k] = 0, w[k] = 0;
            pos[2] = 0;
            // Spezifische Kraft = Normalkraft nach oben
            for (int k = 0; k < 3; k++) fBody[k] = r[2][k] * (-9.81);
            return;
        }

        // Rotation
        const double I[3] = {p.Ixx, p.Iyy, p.Izz};
        double Iw[3] = {I[0]*w[0], I[1]*w[1], I[2]*w[2]};
        double cx[3] = {w[1]*Iw[2]-w[2]*Iw[1], w[2]*Iw[0]-w[0]*Iw[2], w[0]*Iw[1]-w[1]*Iw[0]};
        for (int k = 0; k < 3; k++) w[k] += (tau[k] - cx[k]) / I[k] * dt;
        const double h = 0.5 * dt;
        double a = q[0], b = q[1], c = q[2], d = q[3];
        q[0] += (-b*w[0] - c*w[1] - d*w[2]) * h;
        q[1] += ( a*w[0] + c*w[2] - d*w[1]) * h;
        q[2] += ( a*w[1] - b*w[2] + d*w[0]) * h;
        q[3] += ( a*w[2] + b*w[1] - c*w[0]) * h;
        double n = sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
        for (double& x : q) x /= n;

        for (int k = 0; k < 3; k++) {
            vel[k] += F[k] / p.m * dt;
            pos[k] += vel[k] * dt;
        }
        // spezifische Kraft = (F - m g) / m im Koerper
        double fs[3] = {F[0] / p.m, F[1] / p.m, (F[2] - p.m * 9.81) / p.m};
        for (int k = 0; k < 3; k++) fBody[k] = r[0][k]*fs[0] + r[1][k]*fs[1] + r[2][k]*fs[2];

        if (pos[2] > 0) {  // Boden
            const double vImpact = vel[2];
            pos[2] = 0;
            onGround = true;
            if (vImpact > 2.5 || tiltDeg() > 60) crashed = true;
            for (int k = 0; k < 3; k++) vel[k] = 0, w[k] = 0;
        }
    }
};

struct Sample {
    double t, rollSp, roll, pitchSp, pitch, p, pSp, q, qSp, r, rSp, alt, m[4];
    int armed;
};

struct RcScript {
    // Rueckgabe: false = kein Frame senden (Failsafe-Test)
    virtual bool get(double t, const Quad& quad, RcCommand& out) = 0;
    virtual ~RcScript() {}
};

// "Pilot", der Hoehe haelt und im Acro-Modus nachlevelt
struct MainScript : RcScript {
    double hoverThr;
    double altTarget = 5.0;
    double lossFrom = 19.0, lossTo = 1e9;  // Funkverlust in diesem Zeitfenster
    explicit MainScript(double h) : hoverThr(h) {}

    bool get(double t, const Quad& qd, RcCommand& rc) override {
        rc.aux[0] = t >= 2.0 ? 1.0f : -1.0f;          // Arm
        const bool acro = t >= 13.0 && t < 18.0;
        rc.aux[1] = acro ? 1.0f : -1.0f;
        rc.roll = rc.pitch = rc.yaw = 0;

        // Hoehe halten (Pilot)
        const double h = -qd.pos[2], hd = -qd.vel[2];
        double r[3][3]; qd.R(r);
        const double cosTilt = std::max(0.5, r[2][2]);
        double thr = (hoverThr + 0.12 * (altTarget - h) - 0.12 * hd) / cosTilt;
        if (t < 2.5) thr = 0;
        else if (t < 3.5) thr = std::min(thr, (t - 2.5) * 1.0);
        rc.throttle = (float)std::max(0.0, std::min(1.0, thr));

        if (t >= 7.0 && t < 8.0) rc.roll = 0.5f;
        if (t >= 9.0 && t < 10.0) rc.pitch = 0.5f;
        if (t >= 11.0 && t < 12.0) rc.yaw = 0.5f;
        if (acro) {
            // Pilot levelt im Acro nach (P-Regler auf Winkel)
            rc.roll = (float)std::max(-0.4, std::min(0.4, -0.012 * qd.rollDeg()));
            rc.pitch = (float)std::max(-0.4, std::min(0.4, 0.012 * qd.pitchDeg()));
            if (t >= 14.0 && t < 14.25) rc.roll = 0.5f;
            if (t >= 16.0 && t < 16.0 + 0.72) { rc.roll = 1.0f; rc.throttle = 0.25f; }
            if (t >= 16.72 && t < 17.0) rc.throttle = (float)std::min(1.0, hoverThr * 1.6);
        }
        if (t >= lossFrom && t < lossTo) return false;
        return true;
    }
};

struct Result {
    double hoverRmsDeg = 0, hoverGyroRms = 0;
    double rollStepFinal = 0, rollStepOvershoot = 0, pitchStepFinal = 0;
    double yawRateMean = 0, yawRateSp = 0;
    double acroRateMean = 0, acroRateSp = 0;
    double flipMinAlt = 1e9;
    bool flipDone = false;
    double failsafeDisarmMs = -1;
    double armTime = -1;
    double maxTiltHover = 0;
    double satFrac = 0;
    bool crashed = false;
    bool disarmedUnexpected = false;
    DisarmReason reason = DisarmReason::None;
    double runawayDisarmT = -1;
    double yawPeak = 0, acroPeak = 0;
    // Failsafe-Sinkstufe
    bool fsLandingSeen = false;
    double fsMaxTilt = 0, altAtLoss = -1, altAtFsEnd = -1, sinkAtFsEnd = 0;
    bool crashAfterLoss = false;
    bool armedAtEnd = false;
    double altAtEnd = 0;
};

static Result runSim(Settings s, QuadParams qp, RcScript& script, double tEnd, std::vector<Sample>* log,
                     unsigned seed = 1) {
    Quad quad;
    quad.p = qp;
    FlightCore core;
    core.begin(&s, 1000.0f);
    CrsfParser parser;

    std::mt19937 rng(seed);
    std::normal_distribution<double> nrm(0, 1);

    const double dtSim = 1.0 / 8000.0;
    const int ctrlDiv = 8;      // 1 kHz Regelung
    const int rcDiv = 32;       // 250 Hz CRSF
    Pt1d gl1[3], gl2[3], al1[3], al2[3];
    for (int k = 0; k < 3; k++) { gl1[k].init(98, dtSim); gl2[k].init(98, dtSim); al1[k].init(94, dtSim); al2[k].init(94, dtSim); }
    for (int k = 0; k < 3; k++) { al1[k].y = al2[k].y = quad.fBody[k] / 9.81; }
    Pt1d wind[3];
    for (auto& wf : wind) wf.init(2.0, dtSim);

    double cmd[4] = {0, 0, 0, 0};
    double vibPhase = 0;
    const Vec3 gyroBias{1.2f, -0.8f, 0.5f};  // Sensor-Offset, muss wegkalibriert werden
    Result res;
    double sumSq = 0, sumG = 0; int nHover = 0, nSat = 0, nArmed = 0;
    double rollStepMax = 0;
    double yawSum = 0; int yawN = 0;
    double acroSum = 0; int acroN = 0;
    bool wasArmed = false;
    double failsafeT = -1;
    double flipRollPrev = 0; double flipAccum = 0;

    const long steps = (long)(tEnd / dtSim);
    for (long i = 0; i < steps; i++) {
        const double t = i * dtSim;

        // ---- Funk ----
        RcCommand dummy;
        bool send = script.get(t, quad, dummy);
        if (i % rcDiv == 0 && send) {
            uint16_t ch[16];
            for (int c = 0; c < 16; c++) ch[c] = kCrsfChMid;
            auto toCh = [](float v) { return (uint16_t)lround(992 + v * 819.5); };
            ch[0] = toCh(dummy.roll);
            ch[1] = toCh(dummy.pitch);
            ch[2] = (uint16_t)lround(172 + dummy.throttle * (1811 - 172));
            ch[3] = toCh(dummy.yaw);
            for (int k = 0; k < 4; k++) ch[4 + k] = toCh(dummy.aux[k]);
            uint8_t buf[64];
            size_t n = crsfBuildRcChannels(buf, ch);
            const uint32_t us = (uint32_t)(t * 1e6);
            for (size_t b = 0; b < n; b++) parser.feed(buf[b], us + (uint32_t)b * 24);
        }
        if (!send && failsafeT < 0 && t > 3) failsafeT = t;

        // ---- Sensoren (MPU6050 + DLPF) ----
        double avgSpd = (quad.spd[0] + quad.spd[1] + quad.spd[2] + quad.spd[3]) / 4;
        vibPhase += 2 * M_PI * (60 + avgSpd * 450) * dtSim;
        double gyroMeas[3], accMeas[3];
        for (int k = 0; k < 3; k++) {
            double vib = qp.vibGyro * avgSpd * sin(vibPhase * (1.0 + 0.13 * k) + k);
            double g = quad.w[k] * 180 / M_PI + vib + qp.gyroNoise * nrm(rng);
            gyroMeas[k] = gl2[k].apply(gl1[k].apply(g));
            double av = qp.vibAcc * avgSpd * sin(vibPhase * (1.0 + 0.07 * k) + 2 * k);
            double a = quad.fBody[k] / 9.81 + av + 0.01 * nrm(rng);
            accMeas[k] = al2[k].apply(al1[k].apply(a));
        }

        // ---- Regler (1 kHz) ----
        if (i % ctrlDiv == 0) {
            RcCommand rc;
            const uint32_t nowUs = (uint32_t)(t * 1e6);
            if (parser.everReceived()) {
                const uint16_t* ch = parser.channels();
                rc.roll = CrsfParser::toSigned(ch[0]);
                rc.pitch = CrsfParser::toSigned(ch[1]);
                rc.throttle = CrsfParser::toUnit(ch[2]);
                rc.yaw = CrsfParser::toSigned(ch[3]);
                for (int k = 0; k < 4; k++) rc.aux[k] = CrsfParser::toSigned(ch[4 + k]);
                rc.ageMs = (nowUs - parser.lastRcUs()) / 1000;
            }
            Vec3 g{(float)gyroMeas[0] + gyroBias.x, (float)gyroMeas[1] + gyroBias.y, (float)gyroMeas[2] + gyroBias.z};
            Vec3 a{(float)accMeas[0], (float)accMeas[1], (float)accMeas[2]};
            core.update(g, a, true, rc, 0.001f);

            const bool armed = core.armed();
            for (int k = 0; k < 4; k++) cmd[k] = armed ? (s.motorIdle + (1 - s.motorIdle) * core.motors()[k]) : 0.0;

            if (armed && res.armTime < 0) res.armTime = t;
            if (failsafeT > 0 && res.altAtLoss < 0) res.altAtLoss = -quad.pos[2];
            if (core.failsafeLanding()) {
                res.fsLandingSeen = true;
                res.fsMaxTilt = std::max(res.fsMaxTilt, quad.tiltDeg());
                res.altAtFsEnd = -quad.pos[2];
                res.sinkAtFsEnd = quad.vel[2];
            }
            res.armedAtEnd = armed;
            res.altAtEnd = -quad.pos[2];
            if (wasArmed && !armed) {
                res.reason = core.lastDisarm();
                if (failsafeT > 0 && core.lastDisarm() == DisarmReason::Failsafe) res.failsafeDisarmMs = (t - failsafeT) * 1000;
                else if (core.lastDisarm() == DisarmReason::Runaway) res.runawayDisarmT = t;
                else res.disarmedUnexpected = true;
            }
            wasArmed = armed;

            if (armed) {
                nArmed++;
                bool sat = false;
                for (int k = 0; k < 4; k++) sat |= core.motors()[k] <= 0.0001f || core.motors()[k] >= 0.9999f;
                if (sat && t > 4) nSat++;
            }

            const double rollT = quad.rollDeg(), pitchT = quad.pitchDeg();
            const double pDeg = quad.w[0] * 180 / M_PI, rDeg = quad.w[2] * 180 / M_PI;
            if (t >= 4.5 && t < 7.0) {
                sumSq += rollT * rollT + pitchT * pitchT;
                sumG += (pDeg * pDeg + quad.w[1] * quad.w[1] * 3283.0);
                nHover++;
                res.maxTiltHover = std::max(res.maxTiltHover, quad.tiltDeg());
            }
            if (t >= 7.0 && t < 8.0) rollStepMax = std::max(rollStepMax, rollT);
            if (t >= 7.6 && t < 8.0) res.rollStepFinal += rollT / 400.0;
            if (t >= 9.6 && t < 10.0) res.pitchStepFinal += pitchT / 400.0;
            if (t >= 11.0 && t < 12.0) res.yawPeak = std::max(res.yawPeak, rDeg);
            if (t >= 14.0 && t < 14.25) res.acroPeak = std::max(res.acroPeak, pDeg);
            if (t >= 11.4 && t < 12.0) { yawSum += rDeg; yawN++; res.yawRateSp = core.rateSetpoint().z; }
            if (t >= 14.08 && t < 14.25) { acroSum += pDeg; acroN++; res.acroRateSp = core.rateSetpoint().x; }
            if (t >= 16.0 && t < 18.0) {
                double d = rollT - flipRollPrev;
                if (d < -180) d += 360;
                if (d > 180) d -= 360;
                flipAccum += d;
                res.flipMinAlt = std::min(res.flipMinAlt, -quad.pos[2]);
            }
            flipRollPrev = rollT;

            if (log && (i % (ctrlDiv * 2) == 0)) {
                Sample sm;
                sm.t = t;
                sm.roll = rollT; sm.pitch = pitchT;
                sm.rollSp = 0; sm.pitchSp = 0;
                if (core.mode() == FlightMode::Angle) {
                    sm.rollSp = rc.roll * s.maxAngle;
                    sm.pitchSp = -rc.pitch * s.maxAngle;
                }
                sm.p = pDeg; sm.q = quad.w[1] * 180 / M_PI; sm.r = rDeg;
                sm.pSp = core.rateSetpoint().x; sm.qSp = core.rateSetpoint().y; sm.rSp = core.rateSetpoint().z;
                sm.alt = -quad.pos[2];
                for (int k = 0; k < 4; k++) sm.m[k] = cmd[k];
                sm.armed = armed;
                log->push_back(sm);
            }
        }

        // ---- Stoerung (gefiltertes Rauschen) ----
        double dist[3];
        for (int k = 0; k < 3; k++) dist[k] = quad.onGround ? 0 : wind[k].apply(qp.windTorque * 8 * nrm(rng));
        quad.step(cmd, dtSim, dist);
        if (quad.crashed && failsafeT < 0) res.crashed = true;
        if (quad.crashed && failsafeT >= 0) res.crashAfterLoss = true;
    }
    if (nHover) { res.hoverRmsDeg = sqrt(sumSq / nHover); res.hoverGyroRms = sqrt(sumG / nHover); }
    res.rollStepOvershoot = res.rollStepFinal > 1 ? (rollStepMax - res.rollStepFinal) / res.rollStepFinal * 100 : 0;
    if (yawN) res.yawRateMean = yawSum / yawN;
    if (acroN) res.acroRateMean = acroSum / acroN;
    res.flipDone = flipAccum > 300;
    res.satFrac = nArmed ? (double)nSat / nArmed : 0;
    return res;
}

static double hoverThrottle(const Settings& s, const QuadParams& p) {
    const double spd = sqrt(p.m * 9.81 / (4 * p.Tmax));
    return (spd - s.motorIdle) / (1 - s.motorIdle);
}

static int g_fail = 0;
static void expect(bool ok, const char* what) {
    printf("  [%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok) g_fail++;
}

static void printResult(const char* name, const Result& r) {
    printf("%-34s hoverRMS=%5.2f deg  gyroRMS=%6.1f dps  maxTilt=%5.1f  roll45/2=%5.1f (OS %4.1f%%)  pitch=%6.1f  "
           "yaw=%6.1f/%5.1f  acro=%6.1f/%5.1f  flip=%d  sat=%4.1f%%  crash=%d\n",
           name, r.hoverRmsDeg, r.hoverGyroRms, r.maxTiltHover, r.rollStepFinal, r.rollStepOvershoot,
           r.pitchStepFinal, r.yawRateMean, r.yawRateSp, r.acroRateMean, r.acroRateSp, (int)r.flipDone,
           r.satFrac * 100, (int)r.crashed);
}

int main(int argc, char** argv) {
    Settings base = defaultSettings();
    // Tuning-Modus: ./sim --tune name=wert ...
    if (argc > 1 && !strcmp(argv[1], "--tune")) {
        for (int i = 2; i < argc; i++) {
            std::string a = argv[i];
            auto eq = a.find('=');
            float* p = paramPtr(base, a.substr(0, eq).c_str());
            if (p) *p = (float)atof(a.substr(eq + 1).c_str());
        }
        QuadParams qp;
        MainScript sc(hoverThrottle(base, qp));
        Result r = runSim(base, qp, sc, 19.0, nullptr);
        printf("yawPeak %.0f/%.0f (%+.0f%%)  acroPeak %.0f/%.0f (%+.0f%%)  angleOS %.1f%%  hoverRMS %.2f  gyroRMS %.1f\n",
               r.yawPeak, r.yawRateSp, (r.yawPeak / r.yawRateSp - 1) * 100, r.acroPeak, r.acroRateSp,
               (r.acroPeak / r.acroRateSp - 1) * 100, r.rollStepOvershoot, r.hoverRmsDeg, r.hoverGyroRms);
        return 0;
    }
    QuadParams qp;

    // ===== Hauptszenario =====
    printf("=== Hauptszenario (5\" Quad, 4S, Standard-PIDs) ===\n");
    std::vector<Sample> log;
    MainScript sc(hoverThrottle(base, qp));
    Result r = runSim(base, qp, sc, 21.0, &log);
    printResult("Standard", r);
    printf("  Schwebegas (Stick) ~ %.2f, gearmt bei t=%.2f s, Failsafe-Disarm nach %.0f ms\n",
           hoverThrottle(base, qp), r.armTime, r.failsafeDisarmMs);
    expect(r.armTime >= 1.99 && r.armTime < 2.05, "Kalibrierung + Armen nach Schalter");
    expect(r.hoverRmsDeg < 1.5, "Schweben ruhig (Lage-RMS < 1.5 deg)");
    expect(fabs(r.rollStepFinal - 22.5) < 1.5, "Angle-Modus: Roll 50% Stick -> 22.5 deg");
    expect(r.rollStepOvershoot < 15, "Angle-Modus: Ueberschwingen < 15 %");
    expect(fabs(r.pitchStepFinal + 22.5) < 1.5, "Angle-Modus: Pitch-Stick vor -> Nase runter 22.5 deg");
    expect(fabs(r.yawRateMean - r.yawRateSp) < 0.15 * fabs(r.yawRateSp), "Yaw-Rate folgt Sollwert (<15 %)");
    expect(fabs(r.acroRateMean - r.acroRateSp) < 0.15 * fabs(r.acroRateSp), "Acro: Roll-Rate folgt Sollwert (<15 %)");
    expect(r.flipDone && r.flipMinAlt > 1.0, "Acro-Flip 360 deg ohne Absturz");
    expect(r.failsafeDisarmMs > 200 && r.failsafeDisarmMs < 300, "Failsafe: Motoren aus nach ~250 ms");
    expect(!r.disarmedUnexpected, "kein unerwartetes Disarm");
    expect(r.satFrac < 0.05, "Motoren selten am Anschlag");

    if (argc > 1) {
        FILE* f = fopen(argv[1], "w");
        fprintf(f, "t,rollSp,roll,pitchSp,pitch,p,pSp,q,qSp,r,rSp,alt,m1,m2,m3,m4,armed\n");
        for (auto& s : log)
            fprintf(f, "%.4f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n", s.t,
                    s.rollSp, s.roll, s.pitchSp, s.pitch, s.p, s.pSp, s.q, s.qSp, s.r, s.rSp, s.alt, s.m[0], s.m[1],
                    s.m[2], s.m[3], s.armed);
        fclose(f);
    }

    // ===== Robustheit =====
    printf("\n=== Robustheit (Modellfehler / falsche Annahmen) ===\n");
    struct Var { const char* name; QuadParams p; Settings s; };
    std::vector<Var> vars;
    auto add = [&](const char* n, auto fq, auto fs) { Var v{n, qp, base}; fq(v.p); fs(v.s); vars.push_back(v); };
    auto noS = [](Settings&) {};
    auto noQ = [](QuadParams&) {};
    add("3S-Akku (Tmax 6 N)", [](QuadParams& p) { p.Tmax = 6.0; }, noS);
    add("staerkerer Antrieb (Tmax 12 N)", [](QuadParams& p) { p.Tmax = 12.0; }, noS);
    add("Traegheit x0.6", [](QuadParams& p) { p.Ixx *= .6; p.Iyy *= .6; p.Izz *= .6; }, noS);
    add("Traegheit x1.6", [](QuadParams& p) { p.Ixx *= 1.6; p.Iyy *= 1.6; p.Izz *= 1.6; }, noS);
    add("langsame Motoren (tau 45 ms)", [](QuadParams& p) { p.tauMotor = 0.045; }, noS);
    add("Vibration x2", [](QuadParams& p) { p.vibGyro *= 2; p.vibAcc *= 2; }, noS);
    add("schwer (650 g)", [](QuadParams& p) { p.m = 0.65; }, noS);
    add("PID x1.6 (Reserve)", noQ, [](Settings& s) { s.rollKp *= 1.6f; s.rollKd *= 1.6f; s.pitchKp *= 1.6f; s.pitchKd *= 1.6f; s.yawKp *= 1.6f; });
    add("PID x0.6", noQ, [](Settings& s) { s.rollKp *= .6f; s.rollKd *= .6f; s.pitchKp *= .6f; s.pitchKd *= .6f; s.yawKp *= .6f; });
    add("Wind x3", [](QuadParams& p) { p.windTorque *= 3; }, noS);
    for (auto& v : vars) {
        MainScript s2(hoverThrottle(v.s, v.p));
        Result rr = runSim(v.s, v.p, s2, 19.0, nullptr, 7);
        printResult(v.name, rr);
        const bool ok = !rr.crashed && !rr.disarmedUnexpected && rr.hoverRmsDeg < 3.0 && rr.flipDone &&
                        fabs(rr.rollStepFinal - 22.5) < 3.0;
        expect(ok, v.name);
    }

    // ===== Failsafe-Sinkstufe (fsThrottle > 0) =====
    printf("\n=== Failsafe-Sinkstufe: Funkverlust bei 5 m Hoehe ===\n");
    {
        Settings s = base;
        const double hov = hoverThrottle(s, qp);
        s.fsThrottle = (float)(hov - 0.01);
        s.fsTime = 3.0f;
        MainScript s2(hov);
        Result rr = runSim(s, qp, s2, 24.0, nullptr, 11);
        printf("  fsThrottle=%.2f (Schwebegas %.2f): Hoehe %.2f m -> %.2f m, Sinkrate am Ende %.2f m/s, max. Neigung %.1f deg, "
               "Motoren aus nach %.0f ms\n", s.fsThrottle, hov, rr.altAtLoss, rr.altAtFsEnd, rr.sinkAtFsEnd, rr.fsMaxTilt,
               rr.failsafeDisarmMs);
        expect(rr.fsLandingSeen, "Sinkstufe aktiv statt sofort aus");
        expect(rr.fsMaxTilt < 5.0, "Sinkstufe: Quad bleibt waagerecht (< 5 deg)");
        expect(rr.altAtFsEnd < rr.altAtLoss - 0.3, "Sinkstufe: Quad sinkt");
        expect(rr.failsafeDisarmMs > 3150 && rr.failsafeDisarmMs < 3350, "Motoren aus nach 250 ms + fsTime");
        expect(!rr.disarmedUnexpected && !rr.crashed, "kein unerwartetes Disarm / Absturz vorher");
    }
    {
        Settings s = base;
        const double hov = hoverThrottle(s, qp);
        s.fsThrottle = (float)(hov - 0.01);
        s.fsTime = 3.0f;
        MainScript s2(hov);
        s2.lossTo = 20.0;  // Funk nach 1 s wieder da
        Result rr = runSim(s, qp, s2, 24.0, nullptr, 12);
        printf("  Funk nach 1 s zurueck: armed am Ende=%d, Hoehe am Ende %.2f m\n", (int)rr.armedAtEnd, rr.altAtEnd);
        expect(rr.fsLandingSeen && rr.armedAtEnd && fabs(rr.altAtEnd - 5.0) < 0.5, "Funk zurueck: Pilot fliegt weiter auf 5 m");
    }

    // ===== Gain-Reserve: ab welchem Faktor wird es instabil? =====
    printf("\n=== Verstaerkungsreserve (P+D gemeinsam skaliert, nur Schweben) ===\n");
    double lastStable = 0;
    for (double k = 1.0; k <= 4.01; k += 0.25) {
        Settings s = base;
        s.rollKp *= k; s.rollKd *= k; s.pitchKp *= k; s.pitchKd *= k;
        MainScript s2(hoverThrottle(s, qp));
        Result rr = runSim(s, qp, s2, 7.0, nullptr, 3);
        const bool stable = rr.hoverGyroRms < 40 && !rr.crashed && !rr.disarmedUnexpected;
        printf("  x%.2f: gyroRMS=%7.1f dps -> %s\n", k, rr.hoverGyroRms, stable ? "stabil" : "SCHWINGT");
        if (!stable) break;
        lastStable = k;
    }
    expect(lastStable >= 2.0, "Verstaerkungsreserve >= 2 (6 dB)");

    // ===== Fehlerfall: Motoren vertauscht -> Runaway-Schutz =====
    printf("\n=== Fehlerfall: M1/M2 falsch angeschlossen ===\n");
    {
        QuadParams bad = qp;
        bad.motorSwap = 0;
        MainScript s2(hoverThrottle(base, bad));
        Result rr = runSim(base, bad, s2, 6.0, nullptr, 5);
        printf("  Disarm-Grund=%d bei t=%.2f s (Runaway=%d)\n", (int)rr.reason, rr.runawayDisarmT, (int)DisarmReason::Runaway);
        expect(rr.reason == DisarmReason::Runaway && rr.runawayDisarmT < 3.6, "Runaway erkannt, Motoren abgeschaltet");
    }

    printf("\nSimulation: %s (%d Fehler)\n", g_fail ? "FEHLGESCHLAGEN" : "ALLES OK", g_fail);
    return g_fail ? 1 : 0;
}
