// ESP32 Flight Controller - Hauptprogramm
//
//   Kern 1, hoechste Prioritaet: Regelschleife 1 kHz (IMU -> FlightCore -> DShot)
//   Arduino loop(): serielle Kommandozeile (CLI), USB 115200 Baud
//
// Siehe README.md fuer Verdrahtung, Inbetriebnahme und Sicherheitshinweise.
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include <atomic>
#include <cstring>

#include "config.h"
#include "core/crsf.h"
#include "core/flight.h"
#include "core/settings.h"
#include "hal/dshot.h"
#include "hal/mpu6050.h"

#if configTICK_RATE_HZ != 1000
#error "FreeRTOS-Tick muss 1000 Hz sein (Arduino-ESP32 Standard)"
#endif

using namespace fc;

static const char* kVersion = "ESP32-FC 1.1";

// ---------------------------------------------------------------------------
// Globale Objekte
// ---------------------------------------------------------------------------
static Settings g_settings;
static FlightCore g_core;
static CrsfParser g_crsf;
static Mpu6050 g_imu;
static DshotOutput g_dshot;
static Preferences g_prefs;
static HardwareSerial& RxSerial = Serial2;
static bool g_imuPresent = false;
static int g_imuAlign = 0;  // aktuell im Treiber eingestellte Ausrichtung

// Momentaufnahme fuer CLI (von der Regelschleife geschrieben)
struct Snapshot {
    bool armed, calibrated, failsafe, fsLanding, airmode, imuPresent;
    uint32_t blockers;
    uint8_t disarmReason, mode;
    float roll, pitch, yaw;
    Vec3 gyro, acc, rateSp;
    float pid[3];
    float motor[4];
    uint16_t ch[16];
    uint32_t rcAgeMs, rcFrames, crcErrors;
    uint8_t lq;
    int16_t rssi;
    float vbat;
    int cells;
    float hoverThr;
    uint32_t loopMaxUs, loopAvgUs, overruns, imuErrors;
};
static Snapshot g_snap;
static portMUX_TYPE g_snapMux = portMUX_INITIALIZER_UNLOCKED;

// Auftraege von der CLI an die Regelschleife
enum Request : uint8_t { REQ_NONE, REQ_ACCCAL, REQ_GYROCAL, REQ_MTEST, REQ_MDIR, REQ_APPLY };
static std::atomic<uint8_t> g_req{REQ_NONE};
static volatile int g_reqMotor = 0;     // 0..3, oder 4 = alle nacheinander
static volatile float g_reqValue = 0;   // Gas 0..1 bzw. Richtung (0/1)
static std::atomic<bool> g_saveRequested{false};

// ---------------------------------------------------------------------------
// Einstellungen laden/speichern
// ---------------------------------------------------------------------------
static void loadSettings() {
    g_settings = defaultSettings();
    g_prefs.begin("fc", true);
    Settings tmp;
    const size_t n = g_prefs.getBytes("set", &tmp, sizeof(tmp));
    g_prefs.end();
    if (n == sizeof(tmp) && tmp.magic == kSettingsMagic && tmp.version == kSettingsVersion) {
        g_settings = tmp;
        Serial.println("Einstellungen aus Flash geladen.");
    } else {
        Serial.println("Keine/alte Einstellungen im Flash -> Standardwerte.");
    }
}

static bool saveSettings() {
    if (g_core.armed()) return false;  // Flash-Schreiben stoppt kurz beide Kerne -> nie im Flug
    g_prefs.begin("fc", false);
    const size_t n = g_prefs.putBytes("set", &g_settings, sizeof(g_settings));
    g_prefs.end();
    return n == sizeof(g_settings);
}

// ---------------------------------------------------------------------------
// I2C / IMU wiederbeleben
// ---------------------------------------------------------------------------
// Typischer Fehler: Stoerung beim Motoranlauf, der MPU6050 haelt SDA mitten in einer
// Uebertragung auf LOW. Wire.begin() taktet SCL, bis der Bus wieder frei ist.
static void i2cBusRestart() {
    Wire.end();
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(3);
}

// ---------------------------------------------------------------------------
// Regelschleife
// ---------------------------------------------------------------------------
static void flightTask(void*) {
    TickType_t lastWake = xTaskGetTickCount();
    uint32_t prevUs = micros();

    // Zustand fuer Motortest / Richtungsbefehl / Piepser
    int mtestMotor = -1;
    float mtestThr = 0;
    uint32_t mtestEndMs = 0;
    bool mtestAll = false;
    int dirMotor = -1, dirStep = 0;
    uint16_t dirCmd = 0;
    uint32_t lastBeaconMs = 0;

    // Akku
    Pt1 vbatLpf;
    vbatLpf.init(1.0f, 0.01f);
    bool vbatInit = false;
    int cells = 0;
    uint32_t bootMs = millis();

    // Statistik
    uint32_t loopMax = 0, loopSum = 0, loopCnt = 0, overruns = 0;
    uint32_t telemTick = 0;
    uint8_t telemIdx = 0;
    uint32_t snapTick = 0;
    float vbat = 0;

    // Funk / IMU-Ueberwachung
    uint32_t lastRcMs = 0;          // millis() des letzten gueltigen RC-Frames
    uint32_t imuErrRun = 0;         // aufeinanderfolgende IMU-Lesefehler
    uint32_t lastImuRecoverMs = 0;

    for (;;) {
        vTaskDelayUntil(&lastWake, 1);
        const uint32_t startUs = micros();
        float dt = (startUs - prevUs) * 1e-6f;
        prevUs = startUs;
        if (dt > 0.0015f) overruns++;
        const uint32_t nowMs = millis();

        // ---- 1. Funk ----
        while (RxSerial.available() > 0) {
            if (g_crsf.feed((uint8_t)RxSerial.read(), micros())) lastRcMs = nowMs;
        }
        RcCommand rc;
        if (g_crsf.everReceived()) {
            const uint16_t* ch = g_crsf.channels();
            rc.roll = CrsfParser::toSigned(ch[RC_CH_ROLL]);
            rc.pitch = CrsfParser::toSigned(ch[RC_CH_PITCH]);
            rc.throttle = CrsfParser::toUnit(ch[RC_CH_THROTTLE]);
            rc.yaw = CrsfParser::toSigned(ch[RC_CH_YAW]);
            rc.aux[0] = CrsfParser::toSigned(ch[RC_CH_AUX1]);
            rc.aux[1] = CrsfParser::toSigned(ch[RC_CH_AUX2]);
            rc.aux[2] = CrsfParser::toSigned(ch[RC_CH_AUX3]);
            rc.aux[3] = CrsfParser::toSigned(ch[RC_CH_AUX4]);
            // millis-basiert: micros() laeuft nach 71 min ueber, dann sah ein alter Frame wieder "frisch" aus
            rc.ageMs = nowMs - lastRcMs;
        }

        // ---- 2. IMU ----
        Vec3 gyro, acc;
        const bool imuOk = g_imuPresent && g_imu.read(gyro, acc);
        imuErrRun = imuOk ? 0 : imuErrRun + 1;
        // Bus haengt: nach 5 Fehlern in Folge neu starten (max. alle 50 ms). Kostet < 1 ms.
        // Disarmed (und wenn der MPU beim Start fehlte) zusaetzlich den Chip neu initialisieren,
        // das dauert ~130 ms und waere im Flug zu lang.
        if (imuErrRun >= 5 && nowMs - lastImuRecoverMs > 50) {
            lastImuRecoverMs = nowMs;
            i2cBusRestart();
            if (!g_core.armed() && (imuErrRun >= 200 || !g_imuPresent)) {
                g_imuPresent = g_imu.begin(Wire, MPU_ADDR, MPU_DLPF_CFG);
                imuErrRun = 5;  // naechster Versuch fruehestens nach weiteren 200 Fehlern
                if (g_imuPresent) g_core.recalibrateGyro();  // Offset nach Chip-Reset neu lernen
            }
        }

        // ---- 3. Auftraege der CLI ----
        const uint8_t req = g_req.exchange(REQ_NONE);
        // Auftraege im armed-Zustand werden verworfen (nie "nach der Landung" ausfuehren!)
        if (req != REQ_NONE && !g_core.armed()) {
            switch (req) {
                case REQ_ACCCAL: g_core.startAccCalibration(); break;
                case REQ_GYROCAL: g_core.recalibrateGyro(); break;
                case REQ_APPLY: {
                    g_core.applySettings();
                    const int align = (int)g_settings.imuAlign;
                    if (align != g_imuAlign) {
                        // Gyro-Offset und Lage stammen aus der alten Ausrichtung -> neu kalibrieren
                        g_imuAlign = align;
                        g_imu.setAlign(align);
                        g_core.recalibrateGyro();
                    }
                    break;
                }
                case REQ_MTEST:
                    mtestAll = (g_reqMotor == 4);
                    mtestMotor = mtestAll ? 0 : g_reqMotor;
                    mtestThr = g_reqValue;
                    mtestEndMs = nowMs + (mtestAll ? 1500 : 2000);
                    break;
                case REQ_MDIR:
                    dirMotor = g_reqMotor;
                    dirCmd = g_reqValue > 0.5f ? DshotOutput::CMD_SPIN_DIR_2 : DshotOutput::CMD_SPIN_DIR_1;
                    dirStep = 0;
                    break;
            }
        }
        const bool cliMotorActive = (mtestMotor >= 0) || (dirMotor >= 0);
        g_core.setCliBlock(cliMotorActive);
        static bool accCalWasActive = false;
        if (accCalWasActive && !g_core.accCalibrationActive()) g_saveRequested.store(true);
        accCalWasActive = g_core.accCalibrationActive();

        // ---- 4. Regelung ----
        g_core.update(gyro, acc, imuOk, rc, dt);

        // ---- 5. Motoren ----
        uint16_t out[4] = {0, 0, 0, 0};
        uint8_t telemMask = 0;
        if (g_core.armed()) {
            mtestMotor = -1;
            dirMotor = -1;
            const float idle = g_core.motorIdle();
            for (int i = 0; i < 4; i++) out[i] = DshotOutput::throttleToValue(idle + (1.0f - idle) * g_core.motors()[i]);
        } else if (mtestMotor >= 0) {
            out[mtestMotor] = DshotOutput::throttleToValue(mtestThr);
            if ((int32_t)(nowMs - mtestEndMs) > 0) {
                if (mtestAll && mtestMotor < 3) { mtestMotor++; mtestEndMs = nowMs + 1500; }
                else mtestMotor = -1;
            }
            // Sicherheitsabbruch: Arm-Schalter an
            if (g_crsf.everReceived() && rc.ageMs < 250 && rc.aux[0] > 0.3f) mtestMotor = -1;
        } else if (dirMotor >= 0) {
            // 10x Richtungsbefehl, 10x Speichern, dann Pause
            if (dirStep < 10) { out[dirMotor] = dirCmd; telemMask = (uint8_t)(1u << dirMotor); }
            else if (dirStep < 20) { out[dirMotor] = DshotOutput::CMD_SAVE; telemMask = (uint8_t)(1u << dirMotor); }
            if (++dirStep > 60) dirMotor = -1;
        } else if (g_core.beaconWanted() && nowMs - lastBeaconMs > 1000) {
            for (auto& o : out) o = DshotOutput::CMD_BEACON1;
            lastBeaconMs = nowMs;
        }
        g_dshot.write(out, telemMask);

        // ---- 6. Akku (100 Hz) ----
        if ((nowMs % 10) == 0) {
            const float v = analogReadMilliVolts(PIN_VBAT) * 0.001f * g_settings.vbatScale;
            if (!vbatInit) { vbatLpf.reset(v); vbatInit = true; }
            vbat = vbatLpf.apply(v);
            if (cells == 0 && nowMs - bootMs > 2000 && vbat > 6.0f && vbat < 26.0f) {
                cells = (int)ceilf(vbat / 4.35f);
            }
        }
        const bool lowBat = cells > 0 && vbat < cells * g_settings.vbatWarnCell;

        // ---- 7. CRSF-Telemetrie (alle 33 ms ein Frame) ----
        if (++telemTick >= 33 && g_crsf.everReceived()) {
            telemTick = 0;
            uint8_t buf[64];
            size_t n = 0;
            switch (telemIdx++ % 3) {
                case 0: {
                    int pct = 0;
                    if (cells > 0) pct = (int)clampf((vbat / cells - 3.5f) / 0.7f * 100.0f, 0, 100);
                    n = crsfBuildBattery(buf, vbat, 0, 0, (uint8_t)pct);
                    break;
                }
                case 1:
                    n = crsfBuildAttitude(buf, g_core.attitude().pitchRad(), g_core.attitude().rollRad(),
                                          g_core.attitude().yawRad());
                    break;
                default: {
                    const char* m;
                    if (!g_core.calibrated()) m = "CAL";
                    else if (g_core.failsafeLanding()) m = "FS-LAND";
                    else if (g_core.failsafe()) m = "!FS!";
                    else if (lowBat) m = g_core.armed() ? "LOWBAT" : "LOWBAT*";
                    else if (g_core.mode() == FlightMode::Acro) m = g_core.armed() ? "ACRO" : "ACRO*";
                    else m = g_core.armed() ? "ANGL" : "ANGL*";
                    n = crsfBuildFlightMode(buf, m);
                }
            }
            if (n && RxSerial.availableForWrite() >= (int)n) RxSerial.write(buf, n);
        }

        // ---- 8. LED ----
        bool led;
        if (!g_core.calibrated()) led = (nowMs / 50) % 2;                         // schnell: Kalibrierung
        else if (g_core.failsafeLanding()) led = (nowMs / 80) % 2;                // hektisch: Failsafe-Sinkflug
        else if (g_core.armed()) led = lowBat ? ((nowMs / 150) % 2) : true;       // an (blinkt bei Unterspannung)
        else if (g_core.failsafe() || !g_crsf.everReceived()) led = (nowMs % 1000) < 100;  // kurzer Blitz: kein Funk
        else led = (nowMs / 500) % 2;                                              // langsam: bereit
        digitalWrite(PIN_LED, led ? HIGH : LOW);

        // ---- 9. Statistik / Snapshot ----
        const uint32_t execUs = micros() - startUs;
        if (execUs > loopMax) loopMax = execUs;
        loopSum += execUs;
        loopCnt++;
        if (++snapTick >= 10) {
            snapTick = 0;
            portENTER_CRITICAL(&g_snapMux);
            g_snap.armed = g_core.armed();
            g_snap.calibrated = g_core.calibrated();
            g_snap.failsafe = g_core.failsafe();
            g_snap.fsLanding = g_core.failsafeLanding();
            g_snap.imuPresent = g_imuPresent;
            g_snap.airmode = g_core.airmodeActive();
            g_snap.blockers = g_core.armBlockers();
            g_snap.disarmReason = (uint8_t)g_core.lastDisarm();
            g_snap.mode = (uint8_t)g_core.mode();
            g_snap.roll = g_core.rollDeg();
            g_snap.pitch = g_core.pitchDeg();
            g_snap.yaw = g_core.yawDeg();
            g_snap.gyro = g_core.gyroFiltered();
            g_snap.acc = acc;
            g_snap.rateSp = g_core.rateSetpoint();
            for (int i = 0; i < 3; i++) g_snap.pid[i] = g_core.pidSum(i);
            for (int i = 0; i < 4; i++) g_snap.motor[i] = g_core.armed() ? g_core.motors()[i] : 0.0f;
            memcpy(g_snap.ch, g_crsf.channels(), sizeof(g_snap.ch));
            g_snap.rcAgeMs = rc.ageMs;
            g_snap.rcFrames = g_crsf.rcFrames();
            g_snap.crcErrors = g_crsf.crcErrors();
            g_snap.lq = g_crsf.link().uplinkLq;
            g_snap.rssi = -(int16_t)g_crsf.link().uplinkRssi1;  // CRSF liefert den Betrag in dBm
            g_snap.vbat = vbat;
            g_snap.hoverThr = g_core.hoverThrottleEstimate();
            g_snap.cells = cells;
            g_snap.loopMaxUs = loopMax;
            g_snap.loopAvgUs = loopCnt ? loopSum / loopCnt : 0;
            g_snap.overruns = overruns;
            g_snap.imuErrors = g_imu.errors();
            portEXIT_CRITICAL(&g_snapMux);
            if (loopCnt > 5000) { loopMax = loopSum = loopCnt = 0; }
        }
    }
}

// ---------------------------------------------------------------------------
// Kommandozeile
// ---------------------------------------------------------------------------
static Snapshot snap() {
    Snapshot s;
    portENTER_CRITICAL(&g_snapMux);
    s = g_snap;
    portEXIT_CRITICAL(&g_snapMux);
    return s;
}

static const char* disarmName(uint8_t r) {
    static const char* n[] = {"-", "Schalter", "FAILSAFE", "IMU-Fehler", "RUNAWAY", "CLI"};
    return r < 6 ? n[r] : "?";
}

static void printBlockers(uint32_t b) {
    if (!b) { Serial.print("keine"); return; }
    if (b & kBlkCalibrating) Serial.print("KALIBRIERUNG ");
    if (b & kBlkNoRx) Serial.print("KEIN_FUNK ");
    if (b & kBlkThrottle) Serial.print("GAS_NICHT_UNTEN ");
    if (b & kBlkSwitch) Serial.print("ARMSCHALTER_ERST_AUS ");
    if (b & kBlkAngle) Serial.print("ZU_SCHRAEG ");
    if (b & kBlkImu) Serial.print("IMU ");
    if (b & kBlkCli) Serial.print("CLI_AKTIV ");
    if (b & kBlkRunaway) Serial.print("RUNAWAY(Schalter aus) ");
}

static void cmdStatus() {
    const Snapshot s = snap();
    Serial.printf("\n%s | %s | Modus %s | Airmode %s | IMU %s\n", kVersion,
                  s.fsLanding ? "FAILSAFE-SINKFLUG" : (s.armed ? "ARMED" : "disarmed"), s.mode ? "ACRO" : "ANGLE",
                  s.airmode ? "aktiv" : "aus", s.imuPresent ? "ok" : "FEHLT");
    Serial.print("Arm-Sperren: ");
    printBlockers(s.blockers);
    Serial.printf("\nLetztes Disarm: %s\n", disarmName(s.disarmReason));
    Serial.printf("Lage: roll %6.1f  pitch %6.1f  yaw %6.1f deg (Trim %.1f/%.1f)\n", s.roll, s.pitch, s.yaw,
                  g_settings.trimRoll, g_settings.trimPitch);
    Serial.printf("Gyro: %6.1f %6.1f %6.1f deg/s   Acc: %5.2f %5.2f %5.2f g\n", s.gyro.x, s.gyro.y, s.gyro.z, s.acc.x,
                  s.acc.y, s.acc.z);
    Serial.printf("Funk: %s, Alter %lu ms, Frames %lu, CRC-Fehler %lu, LQ %u%%, RSSI %d dBm\n",
                  s.rcFrames ? "CRSF" : "nichts empfangen", (unsigned long)(s.rcAgeMs > 99999 ? 99999 : s.rcAgeMs),
                  (unsigned long)s.rcFrames, (unsigned long)s.crcErrors, s.lq, s.rssi);
    if (s.hoverThr > 0)
        Serial.printf("Schwebegas ca. %.0f %% (Tipp: fsThrottle etwas darunter, z.B. %.2f)\n", s.hoverThr * 100,
                      s.hoverThr - 0.05f);
    Serial.printf("Akku: %.2f V (%dS)   Schleife: avg %lu us, max %lu us, Ueberlaeufe %lu, IMU-Fehler %lu\n", s.vbat,
                  s.cells, (unsigned long)s.loopAvgUs, (unsigned long)s.loopMaxUs, (unsigned long)s.overruns,
                  (unsigned long)s.imuErrors);
}

static void cmdHelp() {
    Serial.println(
        "\nBefehle:\n"
        "  status              Zustand, Arm-Sperren, Funk, Akku, Schleifenzeit\n"
        "  imu                 Lage/Gyro/Acc live (Enter = stop)\n"
        "  rc                  Funkkanaele live (Enter = stop)\n"
        "  acccal              Waagerecht-Kalibrierung (Quad gerade hinstellen!), speichert automatisch\n"
        "  gyrocal             Gyro neu kalibrieren\n"
        "  mtest <1-4|all> <%> Motortest OHNE PROPELLER, max 25 %, 2 s (all: 1->4 nacheinander)\n"
        "  mdir <1-4> <n|r>    Motordrehrichtung per DShot setzen (n=normal, r=umgekehrt), OHNE PROPELLER\n"
        "  get [name]          Parameter anzeigen\n"
        "  set <name> <wert>   Parameter setzen (nur disarmed)\n"
        "  save                Parameter dauerhaft speichern\n"
        "  defaults            Standardwerte laden (danach save)\n"
        "  reboot              Neustart");
}

static void cmdGet(const char* name) {
    size_t n;
    const ParamInfo* t = paramTable(n);
    for (size_t i = 0; i < n; i++) {
        if (name && *name && strcmp(name, t[i].name) != 0) continue;
        const float v = *paramPtr(g_settings, t[i].name);
        Serial.printf("  %-14s = %g\n", t[i].name, v);
    }
}

static bool waitEnterOr(uint32_t periodMs) {
    const uint32_t t0 = millis();
    while (millis() - t0 < periodMs) {
        if (Serial.available()) {
            while (Serial.available()) Serial.read();
            return true;
        }
        delay(2);
    }
    return false;
}

static void handleLine(char* line) {
    char* argv[4] = {nullptr, nullptr, nullptr, nullptr};
    int argc = 0;
    for (char* tok = strtok(line, " \t"); tok && argc < 4; tok = strtok(nullptr, " \t")) argv[argc++] = tok;
    if (argc == 0) return;
    const char* c = argv[0];
    const bool armed = snap().armed;

    if (!strcmp(c, "help") || !strcmp(c, "?")) cmdHelp();
    else if (!strcmp(c, "status")) cmdStatus();
    else if (!strcmp(c, "imu")) {
        Serial.println("roll pitch yaw | gyro x y z | acc x y z   (Enter = stop)");
        do {
            const Snapshot s = snap();
            Serial.printf("%6.1f %6.1f %6.1f | %7.1f %7.1f %7.1f | %5.2f %5.2f %5.2f\n", s.roll, s.pitch, s.yaw,
                          s.gyro.x, s.gyro.y, s.gyro.z, s.acc.x, s.acc.y, s.acc.z);
        } while (!waitEnterOr(100));
    } else if (!strcmp(c, "rc")) {
        Serial.println("Roll Pitch Gas Yaw AUX1 AUX2 AUX3 AUX4 (us)  (Enter = stop)");
        do {
            const Snapshot s = snap();
            for (int i = 0; i < 8; i++) Serial.printf("%5d ", (int)(988 + (s.ch[i] - 172) * 1024 / 1639));
            Serial.printf(" LQ %u%%\n", s.lq);
        } while (!waitEnterOr(100));
    } else if (!strcmp(c, "acccal")) {
        if (armed) { Serial.println("Nicht im armed-Zustand."); return; }
        g_req.store(REQ_ACCCAL);
        Serial.println("Waagerecht-Kalibrierung laeuft (0.5 s) ...");
        delay(800);
        Serial.printf("Trim: roll %.2f, pitch %.2f deg\n", g_settings.trimRoll, g_settings.trimPitch);
    } else if (!strcmp(c, "gyrocal")) {
        g_req.store(REQ_GYROCAL);
        Serial.println("Gyro-Kalibrierung neu gestartet - nicht bewegen.");
    } else if (!strcmp(c, "mtest")) {
        if (armed || argc < 3) { Serial.println("Nutzung: mtest <1-4|all> <prozent>  (nur disarmed, OHNE PROPELLER)"); return; }
        const bool all = !strcmp(argv[1], "all");
        const int m = all ? 4 : atoi(argv[1]) - 1;
        float pct = atof(argv[2]);
        // m == 4 nur ueber "all" (sonst wuerde "mtest 5" alle Motoren starten)
        if ((!all && (m < 0 || m > 3)) || pct <= 0) { Serial.println("Ungueltig. Motor 1-4 oder all."); return; }
        if (pct > 25) pct = 25;
        g_reqMotor = m;
        g_reqValue = pct / 100.0f;
        g_req.store(REQ_MTEST);
        Serial.printf("Motortest %s mit %.0f %% (Arm-Schalter an = Abbruch)\n", all ? "M1..M4" : argv[1], pct);
    } else if (!strcmp(c, "mdir")) {
        if (armed || argc < 3) { Serial.println("Nutzung: mdir <1-4> <n|r>"); return; }
        const int m = atoi(argv[1]) - 1;
        if (m < 0 || m > 3) { Serial.println("Motor 1-4."); return; }
        g_reqMotor = m;
        g_reqValue = (argv[2][0] == 'r') ? 1.0f : 0.0f;
        g_req.store(REQ_MDIR);
        Serial.println("Richtungsbefehl gesendet. Mit 'mtest' pruefen.");
    } else if (!strcmp(c, "get")) {
        cmdGet(argc > 1 ? argv[1] : nullptr);
    } else if (!strcmp(c, "set")) {
        if (armed) { Serial.println("Nicht im armed-Zustand."); return; }
        if (argc < 3) { Serial.println("Nutzung: set <name> <wert>"); return; }
        float* p = paramPtr(g_settings, argv[1]);
        if (!p) { Serial.println("Unbekannter Parameter. 'get' listet alle."); return; }
        *p = atof(argv[2]);
        g_req.store(REQ_APPLY);
        Serial.printf("%s = %g  (mit 'save' dauerhaft speichern)\n", argv[1], *p);
    } else if (!strcmp(c, "save")) {
        Serial.println(saveSettings() ? "Gespeichert." : "Speichern fehlgeschlagen (armed?).");
    } else if (!strcmp(c, "defaults")) {
        if (armed) return;
        // Einbau-abhaengige Werte behalten (Trimmung, IMU-Ausrichtung, Spannungsteiler)
        const Settings old = g_settings;
        g_settings = defaultSettings();
        g_settings.trimRoll = old.trimRoll;
        g_settings.trimPitch = old.trimPitch;
        g_settings.imuAlign = old.imuAlign;
        g_settings.vbatScale = old.vbatScale;
        g_req.store(REQ_APPLY);
        Serial.println("Standardwerte geladen (Trimmung, IMU-Ausrichtung, Akku-Faktor behalten). 'save' zum Speichern.");
    } else if (!strcmp(c, "reboot")) {
        if (armed) return;
        ESP.restart();
    } else {
        Serial.println("Unbekannt. 'help' fuer Befehle.");
    }
}

// ---------------------------------------------------------------------------
// Setup / Loop
// ---------------------------------------------------------------------------
void setup() {
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);

    // RMT/DShot frueh initialisieren; die Regelschleife sendet ab dem Start "0" (Motoren aus)
    const int motorPins[4] = {PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3, PIN_MOTOR4};
    const bool dshotOk = g_dshot.begin(motorPins, DSHOT_KBIT);

    Serial.begin(CLI_BAUD);
    delay(300);
    Serial.printf("\n\n%s\n", kVersion);
    if (!dshotOk) Serial.println("FEHLER: RMT/DShot-Init fehlgeschlagen!");

    loadSettings();

    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);

    RxSerial.setRxBufferSize(512);
    RxSerial.begin(kCrsfBaud, SERIAL_8N1, PIN_RX_FROM_RECEIVER, PIN_TX_TO_RECEIVER);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(3);
    g_imuPresent = g_imu.begin(Wire, MPU_ADDR, MPU_DLPF_CFG);
    g_imuAlign = (int)g_settings.imuAlign;
    g_imu.setAlign(g_imuAlign);
    if (g_imuPresent) {
        Serial.printf("MPU6050 gefunden (WHO_AM_I = 0x%02X%s)\n", g_imu.whoAmI(),
                      g_imu.whoAmI() == 0x68 ? "" : ", Klon - sollte trotzdem gehen");
    } else {
        Serial.println("FEHLER: MPU6050 nicht gefunden! Verdrahtung SDA/SCL/VCC/GND pruefen. Armen gesperrt.");
    }

    g_core.begin(&g_settings, (float)LOOP_HZ);

    // Regelschleife: Kern 1, hoechste Prioritaet
    xTaskCreatePinnedToCore(flightTask, "flight", 8192, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);

    Serial.println("Gyro-Kalibrierung: Quad 1 s nicht bewegen ...");
    Serial.println("'help' fuer Befehle.");
}

void loop() {
    static char line[96];
    static size_t len = 0;

    if (g_saveRequested.exchange(false)) {
        if (saveSettings()) Serial.printf("Trimmung gespeichert: roll %.2f, pitch %.2f\n", g_settings.trimRoll, g_settings.trimPitch);
    }

    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            line[len] = 0;
            handleLine(line);
            len = 0;
            Serial.print("> ");
        } else if (len < sizeof(line) - 1) {
            line[len++] = c;
        }
    }
    delay(5);
}
