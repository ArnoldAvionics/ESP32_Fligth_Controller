# ESP32-FC – Flight Controller from scratch

Eigener Flight Controller für einen 5"-Quad (Nighthawk-Rahmen) auf Basis
**ESP32 + MPU6050**, Empfänger **ExpressLRS (CRSF)**, **4in1-ESC mit DShot300**.

| | |
|---|---|
| Regelschleife | 1 kHz, FreeRTOS-Task auf Kern 1 |
| Lage | Mahony-Filter (Quaternion), Accel-Gewichtung gegen Beschleunigungsfehler |
| Regelung | Kaskade: Winkel-P (Angle) → Drehraten-PID (D auf Messung, Anti-Windup) |
| Mixer | Quad-X, Betaflight-Motorreihenfolge, Airmode/Entsättigung |
| Modi | Angle (Selbstnivellierung) und Acro |
| Sicherheit | Arm nur per Schalterflanke + Gas unten + Funk ok + < 25° Neigung, Failsafe 250 ms (optional waagerechte Sinkstufe), Runaway-Schutz, IMU-Ausfall → Disarm, I2C-Bus-Recovery |
| Telemetrie | Akku, Lage, Flugmodus zurück zur Fernsteuerung (EdgeTX) |
| Extras | CLI über USB: Live-Daten, Motortest, Motorrichtung per DShot, Parameter im Flash, Piepser (Quad suchen) |

## Projektstruktur

```
src/
  main.cpp          Regelschleife, Telemetrie, CLI
  config.h          Pins & Takt  (ESP32 klassisch und ESP32-S3)
  core/             plattformunabhängig, auf dem PC getestet
    flight.*        Arming, Failsafe, Modi, PID, Mixer-Aufruf, Runaway-Schutz
    attitude.*      Mahony-Filter
    pid.h mixer.*   Regler, Mixer
    crsf.*          CRSF-Parser + Telemetrie-Frames
    settings.*      alle Parameter + Standardwerte
  hal/
    mpu6050.*       I2C-Treiber (1 kHz, ±2000°/s, ±8 g, Ausrichtung)
    dshot.*         DShot300 über RMT (4 Kanäle)
host/               PC-Tests: Unit-Tests, Flugsimulation, Compile-Check (CMake oder run_tests.sh)
```

## Bauen & Flashen

**PlatformIO (empfohlen):** Ordner öffnen → `pio run -t upload` → `pio device monitor`.
Die `platformio.ini` nutzt *pioarduino* (Arduino-ESP32 Core 3.x).

**Arduino IDE:** Boardpaket „esp32 by Espressif“ **Version 3.x**, Board „ESP32 Dev Module“,
den Ordner `esp32-fc` öffnen (`esp32-fc.ino`).

**PC-Tests** (laufen auf jedem PC ohne ESP32, Windows/Linux/macOS):

```
cd host
cmake -S . -B build
cmake --build build
./build/test_core            (Windows/Visual Studio: build\Release\test_core.exe bzw. build\Debug\…)
./build/sim log.csv          Simulation, schreibt log.csv
python plot.py log.csv sim_result.png     (braucht: pip install matplotlib)
```

Ohne CMake: `host/run_tests.sh` (braucht nur g++, z. B. unter WSL/MSYS2).
`./sim --tune rollKp=0.0015 rollKd=0.00003` probiert andere Werte in der Simulation aus.

## Verdrahtung (ESP32 DevKit / D1 Mini)

```
 LiPo 4S ──XT60──► 4in1-ESC (BAT+/-)  + 1500 µF Elko direkt an die ESC-Pads
                      │
                      ├── Motoren M1..M4
                      │
 ESC 8-Pin-Stecker:   GND ─────────────────────────► ESP32 GND
  (Pads am ESC        M1  ─────────────────────────► GPIO25
   beschriftet!)      M2  ─────────────────────────► GPIO26
                      M3  ─────────────────────────► GPIO27
                      M4  ─────────────────────────► GPIO33
                      VBAT/CURR  NICHT an den ESP32!

 BAT+ ─► Matek Micro BEC (5 V) ─► ESP32 5V/VIN, ELRS 5V, MPU6050 VCC
 BAT+ ─► 100 kΩ ─┬─► GPIO34     (Akkuspannung, vbatScale = 11)
                 ├─ 10 kΩ ─► GND
                 └─ 100 nF ─► GND

 MPU6050 (GY-521):  SDA ► GPIO21, SCL ► GPIO22, VCC ► 5 V, GND ► GND, AD0 ► GND
                    Pfeil "X" zeigt nach VORNE, Bauteilseite oben (sonst imuAlign)
 ELRS RP1 V2:       TX ► GPIO16, RX ► GPIO17, 5V, GND
 LED:               Onboard GPIO2
```

Motorposition (von oben, Nase vorne), Standard „props in“:

```
    M4 (CW)     M2 (CCW)
          vorne
          [FC]
    M3 (CCW)    M1 (CW)
```

Hinweise:
* Alle Massen verbinden (ESC-GND ↔ ESP32-GND), Signalleitungen kurz halten.
* MPU6050 **weich lagern** (Gummidämpfer/doppelseitiges Schaumband) – der MPU6050 ist vibrationsempfindlich.
* Bei ESP32-**WROVER**-Modulen sind GPIO16/17 durch PSRAM belegt → andere Pins in `config.h`.
* Spannungsteiler 100k/10k: Bei 4S voll liegen nur 1,5 V am ADC. Der ESP32-ADC ist nur bis ca. 2,45 V
  linear; der alte 47k/10k-Teiler lag mit 2,95 V darüber. Wer schon 47k/10k verbaut hat: `set vbatScale 5.7`.
* USB und Akku gleichzeitig: viele DevKits haben eine Diode in VIN, manche nicht. Im Zweifel beim Konfigurieren mit Akku die Propeller ab und nur kurz.

## Fernsteuerung (EdgeTX + ELRS)

* Kanalreihenfolge **AETR**: Ch1 Roll, Ch2 Pitch, Ch3 Gas, Ch4 Yaw
* **Ch5 (AUX1) = Arm-Schalter**, 2-stufig (bei ELRS Pflicht für Ch5)
* Ch6 (AUX2) = Modus: unten Angle, oben Acro
* Ch7 (AUX3) = Piepser (Quad im Gras finden)
* Empfänger + Sender auf gleiche ELRS-Hauptversion und Bindphrase; in der EU die **LBT**-Variante/Regulatorik nutzen
* Telemetrie → „Sensoren suchen“: Akkuspannung (RxBt), FM, Lage
* Empfänger-Failsafe muss „keine Signale“ sein (bei ELRS mit CRSF Standard), damit der FC den Funkverlust erkennt

## Inbetriebnahme – Schritt für Schritt

**Propeller erst bei Schritt 8 montieren.**

1. **Flashen**, seriellen Monitor (115200) öffnen. Erwartet: `MPU6050 gefunden`. `status` eingeben.
2. **IMU-Richtung prüfen** mit `imu` (Enter beendet):
   rechte Seite runter → **roll +**, Nase hoch → **pitch +**, Nase nach rechts drehen → **gyro z +**.
   Falls nicht: `set imuAlign 1` (2, 3, … 4–7 = kopfüber), `save`, erneut prüfen.
3. Quad waagerecht hinstellen → `acccal` (speichert automatisch).
4. **Funk**: binden, `rc` eingeben. Stick rechts/vorne/rechts → ~2000, Gas unten → ~988, Schalter Ch5 schaltet.
5. **Akku anstecken** (ohne Props). ESCs piepen. `status` → Spannung prüfen, ggf. `set vbatScale …` anpassen.
6. **Motortest**: `mtest all 8` → M1, M2, M3, M4 drehen nacheinander je 1,5 s.
   Position mit dem Bild oben vergleichen, Drehrichtung mit Klebestreifen am Motor prüfen.
   * falsche Richtung: `mdir <motor> r` (bzw. `n`) **oder** zwei Motorkabel tauschen
   * falsche Position: Pinreihenfolge in `config.h` tauschen
7. **Regelrichtung prüfen**: Arm-Schalter an (Gas unten), Gas auf ~20 %, Angle-Modus.
   Quad rechts runterkippen → **rechte** Motoren (M1, M2) drehen hörbar höher. Nase runter → **vordere** höher.
   Sender ausschalten → Motoren stoppen innerhalb 0,25 s (Failsafe).
   Sender wieder an → Quad armt **nicht** von selbst; Arm-Schalter erst aus, dann wieder an.
8. **Erstflug**: Propeller drauf (Drehrichtung!), draußen, Angle-Modus, Abstand halten, kurze Hüpfer.
   Arm-Schalter = Not-Aus.

## Tuning per CLI

`get` zeigt alle Parameter, `set name wert`, dann `save`. Startwerte sind in einer Simulation
(5"-Quad ~500 g, 2207 2400KV, 4S) auf ~3-fache Verstärkungsreserve ausgelegt.

| Problem | Maßnahme |
|---|---|
| schnelles Zittern/Summen, warme Motoren | `rollKd`/`pitchKd` −20 %, ggf. `dtermLpf` 50 |
| langsames Schwingen | `rollKp`/`pitchKp` −20 % |
| schwammig, reagiert träge | Kp +15 % (in Schritten) |
| driftet in Angle | `acccal` auf ebener Fläche |
| zu wild für Anfänger | `set thrMax 0.7`, `set rateRoll 300` usw. |

## Failsafe-Sinkstufe (optional)

Standard (`fsThrottle 0`): bei Funkverlust gehen die Motoren nach 0,25 s aus, der Quad fällt.
Mit `fsThrottle > 0` sinkt der Quad stattdessen **waagerecht** (Angle-Modus, Sticks Mitte) mit diesem Gas,
für `fsTime` Sekunden, danach Motoren aus. Kommt der Funk vorher zurück, fliegt der Pilot normal weiter.
Am Boden (noch nicht abgehoben) gehen die Motoren immer sofort aus.

Einstellen: einige Sekunden ruhig schweben, landen, `status` zeigt das geschätzte **Schwebegas**.
`fsThrottle` etwas darunter setzen (z. B. 0,05 weniger), `fsTime` passend zur üblichen Flughöhe.

**Wichtig:** Ohne Barometer weiß der FC nicht, wie hoch er ist. Die Sinkrate hängt vom Gewicht und vom
Akkustand ab. In der Simulation sinkt der Quad mit 1 % unter Schwebegas in 3 s nur ca. 1 m. Erst am Boden
testen (Quad festhalten/fesseln, Sender aus), dann aus geringer Höhe über weichem Untergrund.

## Bewusste Grenzen

* Failsafe ohne Höhenmessung: entweder Motoren aus oder zeitgesteuertes Sinken (siehe oben).
* Keine Barometer/GPS/OSD/Blackbox.
* MPU6050 ist ein älterer Sensor (max. 1 kHz). Für mehr Performance später z. B. ICM-42688 über SPI.
* Nicht für Flüge über Menschen gedacht.
