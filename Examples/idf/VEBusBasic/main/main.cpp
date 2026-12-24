// VEBusBasic for ESP-IDF: passive monitoring of a Victron Multiplus.
//
// Build:   idf.py set-target esp32 && idf.py build flash monitor
// Wiring:  RS485 transceiver on UART1, DE/RE on RE_PIN (-1 for an auto-direction
//          transceiver). Read the hardware notes in the VEBus README first
//          (high impedance bus, no termination, no galvanic isolation).

#include "VEBus.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "vebus_basic";

// Pins of the LILYGO T-CAN485 - adjust for your board
static const int UART_NUM = 1;
static const int8_t RX_PIN = 21;
static const int8_t TX_PIN = 22;
static const int8_t RE_PIN = 17;
// T-CAN485 only: 5 V supply and /SHDN of the RS485 transceiver (-1 = not used)
static const int PIN_5V_EN = 16;
static const int PIN_RS485_SE = 19;

static void enable_output(int pin)
{
    if (pin < 0) return;
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, 1);
}

extern "C" void app_main(void)
{
    enable_output(PIN_5V_EN);
    enable_output(PIN_RS485_SE);

    static VEBus vebus(UART_NUM, RX_PIN, TX_PIN, RE_PIN);
    vebus.SetLogLevel(VEBus::LogLevel::Warning);   // library messages go to esp_log (tag "vebus", debug level)
    if (!vebus.Setup())
    {
        ESP_LOGE(TAG, "VEBus setup failed");
        return;
    }
    ESP_LOGI(TAG, "VEBus started on UART%d (rx %d, tx %d, re %d)", UART_NUM, RX_PIN, TX_PIN, RE_PIN);

    TickType_t lastPrint = xTaskGetTickCount();
    while (true)
    {
        // Housekeeping + callbacks; must be called regularly from one task
        vebus.Maintain();

        if (xTaskGetTickCount() - lastPrint >= pdMS_TO_TICKS(5000))
        {
            lastPrint = xTaskGetTickCount();

            DcInfo dc = vebus.GetDcInfo();
            ESP_LOGI(TAG, "DC: %.2f V, charging %.1f A, inverting %.1f A",
                     dc.Voltage, dc.CurrentCharging, dc.CurrentInverting);

            MasterMultiLed led = vebus.GetMasterMultiLed();
            ESP_LOGI(TAG, "LED: mains %d bulk %d absorption %d float %d inverter %d, input limit %.1f A",
                     led.LEDon.MainsOn, led.LEDon.Bulk, led.LEDon.Absorption, led.LEDon.Float,
                     led.LEDon.InverterOn, led.ActualInputCurrentLimitA);

            uint8_t phase = vebus.NewAcInfoAvailable();
            if (phase != 0)
            {
                AcInfo ac = vebus.GetAcInfo(phase);
                ESP_LOGI(TAG, "AC phase 0x%02X: in %.1f V / %.1f A, out %.1f V / %.1f A",
                         phase, ac.MainVoltage, ac.MainCurrent, ac.InverterVoltage, ac.InverterCurrent);
            }

            ESP_LOGI(TAG, "checksum errors %u, FIFO %u",
                     (unsigned)vebus.GetChecksumErrorCount(), (unsigned)vebus.GetFifoSize());
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
