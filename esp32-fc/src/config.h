// config.h - Hardware-Konfiguration (Pins, Takt). Alles Fluglogische steht in core/settings.cpp
#pragma once

// ---------------------------------------------------------------------------
// Pinbelegung
// ---------------------------------------------------------------------------
#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3 (z.B. Waveshare ESP32-S3-Zero)
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9
#define PIN_RX_FROM_RECEIVER 5   // ESP32 RX  <- Empfaenger TX
#define PIN_TX_TO_RECEIVER 6     // ESP32 TX  -> Empfaenger RX
#define PIN_MOTOR1 1             // hinten rechts
#define PIN_MOTOR2 2             // vorne rechts
#define PIN_MOTOR3 3             // hinten links
#define PIN_MOTOR4 4             // vorne links
#define PIN_VBAT 7               // ADC1, ueber Spannungsteiler 100k/10k
#define PIN_LED 13               // externe LED (S3-Zero hat nur eine RGB-LED an GPIO21)
#else
// ESP32 klassisch (ESP32-WROOM DevKit / D1 Mini ESP32)
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22
#define PIN_RX_FROM_RECEIVER 16  // ESP32 RX  <- Empfaenger TX   (Achtung: bei WROVER-Modulen belegt!)
#define PIN_TX_TO_RECEIVER 17    // ESP32 TX  -> Empfaenger RX
#define PIN_MOTOR1 25            // hinten rechts  -> ESC M1
#define PIN_MOTOR2 26            // vorne rechts   -> ESC M2
#define PIN_MOTOR3 27            // hinten links   -> ESC M3
#define PIN_MOTOR4 33            // vorne links    -> ESC M4
#define PIN_VBAT 34              // ADC1_CH6 (nur Eingang), Spannungsteiler 100k/10k
#define PIN_LED 2                // Onboard-LED
#endif

// ---------------------------------------------------------------------------
// Takt / Busse
// ---------------------------------------------------------------------------
#define LOOP_HZ 1000             // Regelschleife (MPU6050 liefert 1 kHz)
#define DSHOT_KBIT 300           // DShot300 (BLHeli_S / Bluejay / AM32 / BLHeli_32)
#define MPU_ADDR 0x68            // AD0 an GND
#define MPU_DLPF_CFG 2           // 2 = 98 Hz Gyro-Tiefpass, ~2.8 ms Verzoegerung
#define I2C_CLOCK_HZ 400000
#define CLI_BAUD 115200

// ---------------------------------------------------------------------------
// Funk-Kanaele (EdgeTX/ELRS Standard: AETR, AUX1 = Ch5 = Arm)
// ---------------------------------------------------------------------------
#define RC_CH_ROLL 0
#define RC_CH_PITCH 1
#define RC_CH_THROTTLE 2
#define RC_CH_YAW 3
#define RC_CH_AUX1 4             // Arm-Schalter (2-stufig)
#define RC_CH_AUX2 5             // Modus: unten = Angle, oben = Acro
#define RC_CH_AUX3 6             // Piepser (Quad suchen)
#define RC_CH_AUX4 7             // frei
