// Unit-Tests fuer den plattformunabhaengigen Kern (laeuft auf dem PC)
// Bauen: siehe host/run_tests.sh
#include <cmath>
#include <cstdio>
#include <cstring>

#include "core/attitude.h"
#include "core/crsf.h"
#include "core/flight.h"
#include "core/mixer.h"
#include "core/settings.h"

using namespace fc;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (cond) { g_pass++; }                              \
        else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
    } while (0)

static void testCrc() {
    const char* s = "123456789";
    CHECK(crsfCrc8((const uint8_t*)s, 9) == 0xBC, "CRC8 DVB-S2 Pruefwert");
}

static void testCrsfRoundtrip() {
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) ch[i] = (uint16_t)(172 + i * 100);
    ch[2] = 1811;
    uint8_t buf[64];
    size_t n = crsfBuildRcChannels(buf, ch);
    CHECK(n == 26, "RC-Frame Laenge %zu", n);

    CrsfParser p;
    // Muell davor -> Parser muss sich synchronisieren
    const uint8_t junk[] = {0x00, 0x13, 0x37, 0xC8, 0x01};
    uint32_t t = 1000;
    for (uint8_t b : junk) p.feed(b, t += 10);
    t += 5000;  // Pause -> Resync
    bool got = false;
    for (size_t i = 0; i < n; i++) got = p.feed(buf[i], t += 25);
    CHECK(got, "RC-Frame erkannt");
    bool same = true;
    for (int i = 0; i < 16; i++) same &= p.channels()[i] == ch[i];
    CHECK(same, "Kanalwerte identisch");

    // CRC-Fehler
    buf[10] ^= 0x55;
    got = false;
    for (size_t i = 0; i < n; i++) got |= p.feed(buf[i], t += 25);
    CHECK(!got && p.crcErrors() == 1, "kaputter Frame verworfen");

    CHECK(fabsf(CrsfParser::toSigned(992)) < 1e-3f, "Mitte = 0");
    CHECK(fabsf(CrsfParser::toSigned(1811) - 1.0f) < 2e-3f, "Max = +1");
    CHECK(fabsf(CrsfParser::toUnit(172)) < 1e-3f, "Gas min = 0");

    // Telemetrie-Frames muessen sich selbst wieder parsen lassen (CRC korrekt)
    size_t m = crsfBuildBattery(buf, 15.2f, 0, 0, 80);
    CHECK(buf[3] == 0x00 && buf[4] == 152, "Akku 15.2 V -> 152");
    CHECK(crsfCrc8(&buf[2], buf[1] - 1) == buf[m - 1], "Akku-CRC");
    m = crsfBuildFlightMode(buf, "ACRO");
    CHECK(m == 4 + 5 && buf[1] == 7, "Flugmodus-Frame Laenge");
}

static void testMixer() {
    // Roll rechts -> linke Motoren (M3, M4) mehr
    MixerResult r = mixQuadX(0.5f, 0.1f, 0, 0, false, false);
    CHECK(r.motor[2] > r.motor[0] && r.motor[3] > r.motor[1], "Roll rechts: links mehr Schub");
    // Pitch hoch -> vordere Motoren (M2, M4) mehr
    r = mixQuadX(0.5f, 0, 0.1f, 0, false, false);
    CHECK(r.motor[1] > r.motor[0] && r.motor[3] > r.motor[2], "Pitch hoch: vorne mehr Schub");
    // Yaw rechts (props in) -> CCW-Motoren M2, M3 mehr
    r = mixQuadX(0.5f, 0, 0, 0.1f, false, false);
    CHECK(r.motor[1] > r.motor[0] && r.motor[2] > r.motor[3], "Yaw rechts: CCW-Motoren mehr");
    // Airmode bei Gas 0 behaelt Differenz
    r = mixQuadX(0.0f, 0.2f, 0, 0, true, false);
    CHECK(r.motor[2] - r.motor[0] > 0.39f && r.motor[0] >= 0.0f, "Airmode: volle Differenz bei Gas 0");
    // Entsaettigung: alles in [0,1]
    r = mixQuadX(0.9f, 0.5f, 0.5f, 0.3f, true, false);
    bool inRange = true;
    for (float m : r.motor) inRange &= (m >= 0.0f && m <= 1.0f);
    CHECK(inRange && r.saturated, "Entsaettigung haelt Bereich ein");
}

static void testMahonyStatic() {
    // Statische Neigung: roll 20, pitch -10 -> Filter muss dahin konvergieren
    const float r = 20 * kDeg2Rad, p = -10 * kDeg2Rad;
    // Spezifische Kraft in Ruhe = -(unten-Vektor) = -( -sin p, sin r cos p, cos r cos p )
    Vec3 a{sinf(p), -sinf(r) * cosf(p), -cosf(r) * cosf(p)};
    Mahony m;
    m.setGains(2.0f, 0.0f);
    for (int i = 0; i < 20000; i++) m.update(Vec3(), a, 0.001f);
    CHECK(fabsf(m.rollDeg() - 20.0f) < 0.3f, "Mahony roll %.2f", m.rollDeg());
    CHECK(fabsf(m.pitchDeg() + 10.0f) < 0.3f, "Mahony pitch %.2f", m.pitchDeg());

    float rr, pp;
    Mahony::anglesFromAccel(a, rr, pp);
    CHECK(fabsf(rr - 20) < 0.01f && fabsf(pp + 10) < 0.01f, "anglesFromAccel %.2f %.2f", rr, pp);

    // Reine Gyro-Integration: 90 deg/s um x fuer 1 s -> roll 90
    Mahony g;
    g.setGains(0, 0);
    for (int i = 0; i < 1000; i++) g.update(Vec3{90 * kDeg2Rad, 0, 0}, Vec3(), 0.001f);
    CHECK(fabsf(g.rollDeg() - 90.0f) < 0.5f, "Gyro-Integration roll %.2f", g.rollDeg());
}

static void testArmingLogic() {
    Settings s = defaultSettings();
    FlightCore fc;
    fc.begin(&s, 1000);
    RcCommand rc;
    rc.ageMs = 5;
    rc.aux[0] = 1.0f;  // Arm-Schalter beim Start AN -> darf nicht armen
    const Vec3 g{0.3f, -0.2f, 0.1f}, a{0, 0, -1};
    for (int i = 0; i < 1500; i++) fc.update(g, a, true, rc, 0.001f);
    CHECK(fc.calibrated(), "Gyro kalibriert");
    CHECK(!fc.armed() && (fc.armBlockers() & kBlkSwitch), "Schalter beim Start an -> gesperrt");
    rc.aux[0] = -1;
    fc.update(g, a, true, rc, 0.001f);
    rc.throttle = 0.5f;
    rc.aux[0] = 1;
    fc.update(g, a, true, rc, 0.001f);
    CHECK(!fc.armed(), "Gas oben -> nicht armen");
    rc.throttle = 0.0f;
    fc.update(g, a, true, rc, 0.001f);
    CHECK(!fc.armed(), "kein Armen ohne neue Schalterflanke");
    rc.aux[0] = -1; fc.update(g, a, true, rc, 0.001f);
    rc.aux[0] = 1;  fc.update(g, a, true, rc, 0.001f);
    CHECK(fc.armed(), "Armen mit Flanke + Gas unten");
    CHECK(fabsf(fc.gyroBias().x - 0.3f) < 1e-3f, "Gyro-Offset gelernt");
    // Failsafe
    rc.ageMs = 300;
    fc.update(g, a, true, rc, 0.001f);
    CHECK(!fc.armed() && fc.lastDisarm() == DisarmReason::Failsafe, "Failsafe disarmt");
    rc.ageMs = 5;
    fc.update(g, a, true, rc, 0.001f);
    CHECK(!fc.armed(), "nach Failsafe kein automatisches Re-Arm");
    // IMU-Ausfall waehrend armed
    rc.aux[0] = -1; fc.update(g, a, true, rc, 0.001f);
    rc.aux[0] = 1;  fc.update(g, a, true, rc, 0.001f);
    CHECK(fc.armed(), "wieder gearmt");
    for (int i = 0; i < 25; i++) fc.update(g, a, false, rc, 0.001f);
    CHECK(!fc.armed() && fc.lastDisarm() == DisarmReason::ImuFail, "IMU-Ausfall disarmt");

    // Bewegung waehrend Kalibrierung -> Kalibrierung wird wiederholt
    FlightCore f2;
    f2.begin(&s, 1000);
    for (int i = 0; i < 1500; i++) f2.update(Vec3{(i % 2) ? 20.0f : -20.0f, 0, 0}, a, true, rc, 0.001f);
    CHECK(!f2.calibrated(), "wackeln -> nicht kalibriert");
}


// Hilfsfunktion: kalibrieren und armen (Arm-Schalter AUS -> AN)
static void calibrateAndArm(FlightCore& fc, RcCommand& rc, const Vec3& g, const Vec3& a) {
    rc.ageMs = 5;
    rc.throttle = 0;
    rc.aux[0] = -1;
    for (int i = 0; i < 1100; i++) fc.update(g, a, true, rc, 0.001f);
    rc.aux[0] = 1;
    fc.update(g, a, true, rc, 0.001f);
}

static void testLinkLossRearm() {
    // Schalter waehrend Funkverlust umgelegt -> bei Rueckkehr NICHT sofort armen
    Settings s = defaultSettings();
    FlightCore fc;
    fc.begin(&s, 1000);
    RcCommand rc;
    const Vec3 g{0, 0, 0}, a{0, 0, -1};
    rc.ageMs = 5; rc.aux[0] = -1;
    for (int i = 0; i < 1100; i++) fc.update(g, a, true, rc, 0.001f);
    CHECK(fc.calibrated() && !fc.armed(), "bereit, Schalter aus");
    rc.ageMs = 400;  // Funk weg
    for (int i = 0; i < 50; i++) fc.update(g, a, true, rc, 0.001f);
    rc.ageMs = 5; rc.aux[0] = 1;  // Funk zurueck, Schalter steht jetzt auf AN
    for (int i = 0; i < 50; i++) fc.update(g, a, true, rc, 0.001f);
    CHECK(!fc.armed() && (fc.armBlockers() & kBlkSwitch), "nach Funkverlust erst Schalter aus noetig");
    rc.aux[0] = -1; fc.update(g, a, true, rc, 0.001f);
    rc.aux[0] = 1;  fc.update(g, a, true, rc, 0.001f);
    CHECK(fc.armed(), "danach normal armen");
}

static void testLowThrottleInFlight() {
    // Ohne Airmode: am Boden bei Gas 0 keine Regelung, im Flug bei Gas 0 schon
    Settings s = defaultSettings();
    s.airmode = 0;
    FlightCore fc;
    fc.begin(&s, 1000);
    RcCommand rc;
    const Vec3 g0{0, 0, 0}, a{0, 0, -1};
    calibrateAndArm(fc, rc, g0, a);
    CHECK(fc.armed(), "gearmt (ohne Airmode)");
    const Vec3 gRot{60, 0, 0};  // Quad dreht mit 60 deg/s um die Rollachse
    for (int i = 0; i < 20; i++) fc.update(gRot, a, true, rc, 0.001f);
    CHECK(fc.pidSum(0) == 0.0f, "am Boden, Gas 0: keine Regelung (%.4f)", fc.pidSum(0));
    rc.throttle = 0.5f;
    for (int i = 0; i < 20; i++) fc.update(g0, a, true, rc, 0.001f);  // abheben
    rc.throttle = 0.0f;
    for (int i = 0; i < 20; i++) fc.update(gRot, a, true, rc, 0.001f);
    CHECK(fc.pidSum(0) < -0.01f, "im Flug, Gas 0: Regelung bleibt aktiv (%.4f)", fc.pidSum(0));
    CHECK(fc.armed(), "weiter gearmt");
}

static void testFailsafeLanding() {
    const Vec3 g{0, 0, 0}, a{0, 0, -1};
    {   // Sinkstufe aktiv: erst waagerecht sinken, nach fsTime aus
        Settings s = defaultSettings();
        s.fsThrottle = 0.3f; s.fsTime = 1.0f;
        FlightCore fc; fc.begin(&s, 1000);
        RcCommand rc; calibrateAndArm(fc, rc, g, a);
        rc.throttle = 0.5f; rc.roll = 0.8f; rc.aux[1] = 1;  // Acro, Stick rechts
        for (int i = 0; i < 50; i++) fc.update(g, a, true, rc, 0.001f);
        rc.ageMs = 300;
        fc.update(g, a, true, rc, 0.001f);
        CHECK(fc.armed() && fc.failsafeLanding(), "Funkverlust im Flug -> Sinkstufe");
        CHECK(fc.mode() == FlightMode::Angle && fabsf(fc.rateSetpoint().x) < 1.0f, "Sinkstufe: Angle-Modus, Sticks Mitte");
        for (int i = 0; i < 1100; i++) fc.update(g, a, true, rc, 0.001f);
        CHECK(!fc.armed() && fc.lastDisarm() == DisarmReason::Failsafe, "nach fsTime Motoren aus");
    }
    {   // Funk kommt waehrend der Sinkstufe zurueck -> Pilot uebernimmt
        Settings s = defaultSettings();
        s.fsThrottle = 0.3f; s.fsTime = 2.0f;
        FlightCore fc; fc.begin(&s, 1000);
        RcCommand rc; calibrateAndArm(fc, rc, g, a);
        rc.throttle = 0.5f;
        for (int i = 0; i < 50; i++) fc.update(g, a, true, rc, 0.001f);
        rc.ageMs = 300;
        for (int i = 0; i < 500; i++) fc.update(g, a, true, rc, 0.001f);
        rc.ageMs = 5;
        fc.update(g, a, true, rc, 0.001f);
        CHECK(fc.armed() && !fc.failsafeLanding(), "Funk zurueck -> normal weiterfliegen");
    }
    {   // noch nicht abgehoben -> sofort aus, auch mit Sinkstufe
        Settings s = defaultSettings();
        s.fsThrottle = 0.3f;
        FlightCore fc; fc.begin(&s, 1000);
        RcCommand rc; calibrateAndArm(fc, rc, g, a);
        rc.ageMs = 300;
        fc.update(g, a, true, rc, 0.001f);
        CHECK(!fc.armed(), "am Boden: Failsafe sofort aus");
    }
}

static void testSettingsTable() {
    Settings s = defaultSettings();
    float* p = paramPtr(s, "rollKp");
    CHECK(p && *p == s.rollKp, "Parameter per Name");
    *p = 0.5f;
    CHECK(s.rollKp == 0.5f, "Parameter schreiben");
    CHECK(paramPtr(s, "gibtsnicht") == nullptr, "unbekannter Name");
}

int main() {
    testCrc();
    testCrsfRoundtrip();
    testMixer();
    testMahonyStatic();
    testArmingLogic();
    testLinkLossRearm();
    testLowThrottleInFlight();
    testFailsafeLanding();
    testSettingsTable();
    printf("Unit-Tests: %d bestanden, %d fehlgeschlagen\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
