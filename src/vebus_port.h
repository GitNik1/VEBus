// vebus_port.h
//
// Platform port layer of the VEBus library. The core library only talks to the
// small API defined here, so the same sources build on:
//
//  - Arduino-ESP32 (#ifdef ARDUINO): HardwareSerial, RS485 half duplex via the
//    RTS pin (arduino-esp32 >= 2.0.8), Serial logging.
//  - ESP-IDF (e.g. the ESPHome component): native UART driver with RS485 half
//    duplex via the RTS pin, esp_log logging.
//  - Host unit tests (VEBUS_PORT_HOST): stubs from tests/stubs.
//
// All targets need FreeRTOS (task + mutexes), i.e. the ESP32 family.
// RS485 direction control and the "bus idle" wake-up of the communication task
// are fully encapsulated here - the core library never touches a pin or the
// UART driver directly.
//
// Wake-up: the communication task blocks in VebusUart::waitForData(). It is
// released as soon as the bus has been idle for 2 symbols after received data
// (UART RX timeout, ~80 us at 256 kBaud) - the software equivalent of the
// BUSFREE signal of the Victron MK3 interface.

#ifndef _VEBUS_PORT_H
#define _VEBUS_PORT_H

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdarg>
#include <cstdio>

// UART RX ring buffer size. VEBus reads into a chunk buffer of the same size.
#ifndef VEBUS_UART_RX_BUFFER
#define VEBUS_UART_RX_BUFFER 256
#endif

// RX idle time (in symbols) that wakes up the communication task.
#define VEBUS_RX_IDLE_SYMBOLS 2

#if defined(VEBUS_PORT_HOST)
// ============================ Host unit tests ===============================
#include "vebus_port_host.h"

#else
// ====================== ESP32: Arduino and ESP-IDF ==========================
#ifdef ARDUINO
#include <Arduino.h>
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "hal/uart_ll.h"

// ---- Timing -----------------------------------------------------------------
// Not called millis(): this header is visible in the lambdas of an ESPHome config,
// where a global millis() is ambiguous with esphome::millis().
static inline uint32_t vebusMillis() { return (uint32_t) (esp_timer_get_time() / 1000ULL); }

// ---- Carrier sense ----------------------------------------------------------
// True if nobody else is sending: no byte in the hardware FIFO (the driver only
// delivers bytes once the bus is idle again) and no low level on the RX line for
// one symbol (10 bits, 39 us at 256 kBaud).
#define VEBUS_LINE_CHECK_US 40
static inline bool vebusLineIdle(int uartNum, int8_t rxPin) {
  uart_dev_t *hw = UART_LL_GET_HW(uartNum);
  const int64_t start = esp_timer_get_time();
  do {
    if (uart_ll_get_rxfifo_len(hw) > 0) return false;
    if (rxPin >= 0 && gpio_get_level((gpio_num_t) rxPin) == 0) return false;
  } while (esp_timer_get_time() - start < VEBUS_LINE_CHECK_US);
  return true;
}

#ifdef ARDUINO
// ============================ Arduino-ESP32 =================================

// ---- Logging ----------------------------------------------------------------
// Deliberately not called "Serial", so the Arduino global is never shadowed.
struct VebusLogger {
  void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    char buf[192];
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ::Serial.print(buf);
  }
  void println(const char *s = "") { ::Serial.println(s); }
};

// ---- UART (RS485 half duplex) -----------------------------------------------
class VebusUart {
 public:
  ~VebusUart() { end(); }

  // false if the UART is already used by another driver or could not be set up.
  bool begin(int uartNum, int8_t rxPin, int8_t txPin, int8_t rePin, uint32_t baud) {
    end();
    if (uart_is_driver_installed((uart_port_t) uartNum)) return false;  // never take it from its owner
    uartNum_ = uartNum;
    rxPin_ = rxPin;
    serial_ = new HardwareSerial(uartNum);
    serial_->setRxBufferSize(VEBUS_UART_RX_BUFFER);
    serial_->begin(baud, SERIAL_8N1, rxPin, txPin);
    if (!uart_is_driver_installed((uart_port_t) uartNum)) {
      end();
      return false;
    }
    if (rePin >= 0) {
      // DE/RE is driven by the UART hardware via RTS
      serial_->setPins(-1, -1, -1, rePin);
      rs485_ = serial_->setMode(UART_MODE_RS485_HALF_DUPLEX);
      if (!rs485_) {
        end();
        return false;
      }
    }
    serial_->setRxTimeout(VEBUS_RX_IDLE_SYMBOLS);
    serial_->onReceive([this]() {
      if (notifyTask_ != nullptr) xTaskNotifyGive(notifyTask_);
    }, true);
    return true;
  }

  void end() {
    if (serial_ != nullptr) {
      serial_->end();
      delete serial_;
      serial_ = nullptr;
    }
    rs485_ = false;
  }

  // Task that waitForData() is called from (needed for the notification).
  void setNotifyTask(TaskHandle_t task) { notifyTask_ = task; }

  // Blocks until data followed by bus idle was received or timeoutMs expired.
  void waitForData(uint32_t timeoutMs) { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs)); }

  int available() { return (serial_ != nullptr) ? serial_->available() : 0; }

  // Call it right before write(): false if another device is sending.
  bool lineIdle() { return serial_ != nullptr && serial_->available() == 0 && vebusLineIdle(uartNum_, rxPin_); }

  // Non-blocking read of up to len bytes; returns the number actually read.
  int read(uint8_t *buf, int len) {
    if (serial_ == nullptr) return 0;
    return (int) serial_->read(buf, (size_t) len);
  }

  // Write a full frame; the UART driver toggles DE/RE via RTS.
  void write(const uint8_t *buf, size_t len) {
    if (serial_ != nullptr) serial_->write(buf, len);
  }

  // Wait until the last stop bit has left the shifter.
  void waitTxDone() {
    if (serial_ != nullptr) serial_->flush(true);
  }

  void flushInput() {
    if (serial_ != nullptr) serial_->flush(false);
  }

  // true if a collision was detected during the last transmission.
  // Only meaningful in RS485 mode with the receiver always enabled (/RE on GND).
  bool collisionDetected() {
    if (!rs485_ || uartNum_ < 0) return false;
    bool collision = false;
    if (uart_get_collision_flag((uart_port_t) uartNum_, &collision) != ESP_OK) return false;
    return collision;
  }

  bool rs485Mode() const { return rs485_; }

 private:
  HardwareSerial *serial_ = nullptr;
  int uartNum_ = -1;
  int8_t rxPin_ = -1;
  bool rs485_ = false;
  TaskHandle_t notifyTask_ = nullptr;
};

// ---- GPIO (control lines) ---------------------------------------------------
static inline void vebusPinOutput(int8_t pin, bool level) {
  digitalWrite(pin, level ? HIGH : LOW);  // level first: never glitch the line
  pinMode(pin, OUTPUT);
}
static inline void vebusPinWrite(int8_t pin, bool level) { digitalWrite(pin, level ? HIGH : LOW); }

#else
// =============================== ESP-IDF ====================================

#include "freertos/queue.h"
#include "esp_log.h"

// ---- Logging ----------------------------------------------------------------
// Routed to the ESP-IDF log subsystem (tag "vebus", level DEBUG).
struct VebusLogger {
  void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    esp_log_writev(ESP_LOG_DEBUG, "vebus", fmt, ap);
    va_end(ap);
  }
  void println(const char *s = "") { ESP_LOGD("vebus", "%s", s); }
};

// ---- UART (RS485 half duplex) -----------------------------------------------
// RS485 direction control (DE/RE) is done by the driver via the RTS pin, if one
// is configured (rePin >= 0). Without a DE/RE pin (auto-direction transceiver,
// receive-only setup) the UART stays in plain mode.
class VebusUart {
 public:
  ~VebusUart() { end(); }

  // false if the UART is already used by another driver or could not be set up.
  bool begin(int uartNum, int8_t rxPin, int8_t txPin, int8_t rePin, uint32_t baud) {
    end();
    if (uart_is_driver_installed((uart_port_t) uartNum)) return false;  // never take it from its owner
    num_ = (uart_port_t) uartNum;
    rxPin_ = rxPin;

    uart_config_t cfg = {};
    cfg.baud_rate = (int) baud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.rx_flow_ctrl_thresh = 122;
    cfg.source_clk = UART_SCLK_DEFAULT;

    // The event queue delivers UART_DATA on RX timeout -> wakes waitForData()
    if (uart_driver_install(num_, VEBUS_UART_RX_BUFFER, 0, 16, &events_, 0) != ESP_OK) {
      events_ = nullptr;
      return false;
    }
    installed_ = true;
    bool ok = uart_param_config(num_, &cfg) == ESP_OK;
    ok = ok && uart_set_pin(num_, txPin, rxPin, rePin, UART_PIN_NO_CHANGE) == ESP_OK;
    if (ok && rePin >= 0) {
      rs485_ = uart_set_mode(num_, UART_MODE_RS485_HALF_DUPLEX) == ESP_OK;
      ok = rs485_;
    }
    ok = ok && uart_set_rx_timeout(num_, VEBUS_RX_IDLE_SYMBOLS) == ESP_OK;
    if (!ok) end();
    return ok;
  }

  void end() {
    if (installed_ && uart_is_driver_installed(num_)) uart_driver_delete(num_);
    installed_ = false;
    rs485_ = false;
    events_ = nullptr;
  }

  void setNotifyTask(TaskHandle_t) {}  // the event queue is used instead

  // Blocks until the driver reports received data or timeoutMs expired.
  void waitForData(uint32_t timeoutMs) {
    if (events_ == nullptr) {
      vTaskDelay(pdMS_TO_TICKS(timeoutMs));
      return;
    }
    uart_event_t event;
    if (xQueueReceive(events_, &event, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return;
    if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
      uart_flush_input(num_);
      xQueueReset(events_);
    }
  }

  int available() {
    if (!installed_) return 0;
    size_t n = 0;
    uart_get_buffered_data_len(num_, &n);
    return (int) n;
  }

  // Call it right before write(): false if another device is sending.
  bool lineIdle() { return installed_ && available() == 0 && vebusLineIdle(num_, rxPin_); }

  int read(uint8_t *buf, int len) {
    if (!installed_) return 0;
    int n = uart_read_bytes(num_, buf, len, 0);
    return (n < 0) ? 0 : n;
  }

  void write(const uint8_t *buf, size_t len) {
    if (installed_) uart_write_bytes(num_, (const char *) buf, len);
  }

  void waitTxDone() {
    if (installed_) uart_wait_tx_done(num_, pdMS_TO_TICKS(20));
  }

  void flushInput() {
    if (installed_) uart_flush_input(num_);
  }

  bool collisionDetected() {
    if (!rs485_) return false;
    bool collision = false;
    if (uart_get_collision_flag(num_, &collision) != ESP_OK) return false;
    return collision;
  }

  bool rs485Mode() const { return rs485_; }

 private:
  uart_port_t num_ = UART_NUM_1;
  int8_t rxPin_ = -1;
  bool installed_ = false;
  bool rs485_ = false;
  QueueHandle_t events_ = nullptr;
};

// ---- GPIO (control lines) ---------------------------------------------------
static inline void vebusPinOutput(int8_t pin, bool level) {
  gpio_reset_pin((gpio_num_t) pin);
  gpio_set_level((gpio_num_t) pin, level ? 1 : 0);  // level first: never glitch the line
  gpio_set_direction((gpio_num_t) pin, GPIO_MODE_OUTPUT);
}
static inline void vebusPinWrite(int8_t pin, bool level) { gpio_set_level((gpio_num_t) pin, level ? 1 : 0); }

#endif  // ARDUINO

#endif  // VEBUS_PORT_HOST

#endif  // _VEBUS_PORT_H
