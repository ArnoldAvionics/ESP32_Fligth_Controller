// Minimaler Nachbau der Arduino-ESP32 3.x API (nur fuer Compile-Check auf dem PC)
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#define ESP_ARDUINO_VERSION_MAJOR 3
#define HIGH 1
#define LOW 0
#define OUTPUT 0x03
#define SERIAL_8N1 0x800001c
#define configTICK_RATE_HZ 1000
#define configMAX_PRIORITIES 25
typedef uint32_t TickType_t;
typedef void (*TaskFunction_t)(void*);
typedef void* TaskHandle_t;
typedef int BaseType_t;
typedef struct { uint32_t owner; uint32_t count; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0, 0}
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskDelayUntil(TickType_t* const, const TickType_t) {}
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char* const, const uint32_t, void* const, uint32_t, TaskHandle_t* const, const BaseType_t) { return 1; }
unsigned long millis();
unsigned long micros();
void delay(uint32_t);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
uint32_t analogReadMilliVolts(uint8_t pin);
void analogReadResolution(uint8_t bits);
typedef enum { ADC_0db, ADC_2_5db, ADC_6db, ADC_11db, ADC_ATTENDB_MAX } adc_attenuation_t;
void analogSetPinAttenuation(uint8_t pin, adc_attenuation_t attenuation);
// RMT (esp32-hal-rmt.h, Core 3.x)
typedef enum { RMT_RX_MODE = 0, RMT_TX_MODE = 1 } rmt_ch_dir_t;
typedef enum { RMT_MEM_NUM_BLOCKS_1 = 1, RMT_MEM_NUM_BLOCKS_2 = 2 } rmt_reserve_memsize_t;
typedef union {
  struct { uint32_t duration0 : 15; uint32_t level0 : 1; uint32_t duration1 : 15; uint32_t level1 : 1; };
  uint32_t val;
} rmt_data_t;
bool rmtInit(int pin, rmt_ch_dir_t channel_direction, rmt_reserve_memsize_t memsize, uint32_t frequency_Hz);
bool rmtWriteAsync(int pin, rmt_data_t *data, size_t num_rmt_symbols);
bool rmtTransmitCompleted(int pin);
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t* b, size_t n) { size_t k = 0; while (n--) k += write(*b++); return k; }
  size_t print(const char*); size_t println(const char* = "");
  size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  virtual int availableForWrite() { return 0; }
};
class Stream : public Print { public: virtual int available() = 0; virtual int read() = 0; };
class HardwareSerial : public Stream {
 public:
  void begin(unsigned long baud, uint32_t config = SERIAL_8N1, int8_t rxPin = -1, int8_t txPin = -1, bool invert = false, unsigned long timeout_ms = 20000UL, uint8_t rxfifo_full_thrhd = 120);
  size_t setRxBufferSize(size_t);
  int available() override; int read() override; size_t write(uint8_t) override;
  size_t write(const uint8_t* b, size_t n) override;
  int availableForWrite() override;
};
extern HardwareSerial Serial; extern HardwareSerial Serial2;
class EspClass { public: void restart(); };
extern EspClass ESP;
