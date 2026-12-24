#include <Arduino.h>

#include <vector>
#include <VEBusDefinition.h>
#include <VEBus.h>
#include "config.h"

// Remote on/off like a Digital Multi Control.
// Panel detect and standby are pulled to VE.Bus GND (via MOSFETs), then the
// device only reacts to switch commands sent with SetSwitch().
//
// Serial commands: '1' = on, 'c' = charger only, 'i' = inverter only,
//                  '0' = sleep (off), 'p' = release panel detect/standby

VEBus _vEBus(1, RS485_RX_PIN, RS485_TX_PIN, RS485_EN_PIN);

SwitchState switchState = SwitchState::ChargerInverter;
unsigned long lastSendTime = 0;

void setup()
{
    pinMode(RS485_SE_PIN, OUTPUT);
    digitalWrite(RS485_SE_PIN, HIGH);

    pinMode(PIN_5V_EN, OUTPUT);
    digitalWrite(PIN_5V_EN, HIGH);

    Serial.begin(256000);

    // Lines stay open until they are activated
    _vEBus.SetPanelDetectPin(VEBUS_PD_PIN);
    _vEBus.SetStandbyPin(VEBUS_STB_PIN);
    _vEBus.Setup();

    _vEBus.SetStandby(true);
    _vEBus.SetPanelDetect(true);
    _vEBus.SetSwitch(switchState);
}

void loop()
{
    _vEBus.Maintain();

    if (Serial.available())
    {
        char c = Serial.read();
        switch (c)
        {
        case '1': switchState = SwitchState::ChargerInverter; break;
        case 'c': switchState = SwitchState::ChargerOnly; break;
        case 'i': switchState = SwitchState::InverterOnly; break;
        case '0': switchState = SwitchState::Sleep; break;
        case 'p':
            // Back to local control with the front switch
            _vEBus.SetPanelDetect(false);
            _vEBus.SetStandby(false);
            Serial.println("Panel detect and standby released");
            return;
        default: return;
        }
        if (!_vEBus.GetPanelDetect())
        {
            _vEBus.SetStandby(true);
            _vEBus.SetPanelDetect(true);
        }
        _vEBus.SetSwitch(switchState);
        lastSendTime = millis();
        Serial.printf("Switch state 0x%02X\n", switchState);
    }

    // Repeat the switch state while panel detect is active
    if (_vEBus.GetPanelDetect() && millis() - lastSendTime > 1000)
    {
        _vEBus.SetSwitch(switchState);
        lastSendTime = millis();
    }

    delay(10);
}
