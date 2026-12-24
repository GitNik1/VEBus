#include <Arduino.h>

#include <vector>
#include <VEBusDefinition.h>
#include <VEBus.h>
#include "config.h"

// Writes the ESS setpoint (ESS assistant, AssistantRAM0) every 5 seconds.
// The address of the ESS assistant is found automatically: on the first
// request the assistant RAM records are scanned until the ESS assistant
// (ID 5) is found. The Multiplus must be configured for ESS mode 3.
//
// Sign of the setpoint when written directly over VE.Bus/MK3 (Victron "ESS mode
// 2 and 3", reversed compared to the GX grid setpoint): negative = import from
// the grid (charge), positive = feed-in to the grid (discharge). Not tested on a
// device with ESS yet: start with a small value and check it on your system.

VEBus _vEBus(1, RS485_RX_PIN, RS485_TX_PIN, RS485_EN_PIN);

unsigned long lastSendTime = 0;
bool listPrinted = false;
int16_t setpoint = 0;   // watts

void Response(VEBus::ResponseData& data)
{
    if (!data.success)
    {
        Serial.printf("Request id %d failed, error %d\n", data.id, data.error);
        return;
    }

    if (data.command == WinmonCommand::WriteRAMVar)
    {
        Serial.printf("Setpoint written, id %d, RAM ID %d\n", data.id, data.address);
    }
    else if (data.command == WinmonCommand::ReadRAMVar)
    {
        Serial.printf("RAM ID %d = %d\n", data.address, data.valueint32);
    }
}

void PrintAssistants()
{
    for (auto& record : _vEBus.GetAssistants())
    {
        Serial.printf("Assistant ID %u: header RAM %u, %u words%s\n", record.id, record.header, record.size,
            (record.id == ASSISTANT_ID_ESS) ? " (ESS)" : "");
    }
}

void setup()
{
    pinMode(RS485_SE_PIN, OUTPUT);
    digitalWrite(RS485_SE_PIN, HIGH);

    pinMode(PIN_5V_EN, OUTPUT);
    digitalWrite(PIN_5V_EN, HIGH);

    Serial.begin(256000);

    _vEBus.SetResponseCallback(Response);
    _vEBus.SetLogLevel(VEBus::LogLevel::Warning);
    // The assistant header is checked before every write (default). Optional: only every 10 s
    // _vEBus.SetAssistantValidateInterval(10000);
    _vEBus.Setup();
}

void loop()
{
    _vEBus.Maintain();

    if (millis() - lastSendTime > 5000)
    {
        auto result = _vEBus.SetEssSetpoint(setpoint);
        if (result.error != VEBus::RequestError::Success) Serial.printf("SetEssSetpoint error %d\n", result.error);

        // Read back the flags word (AssistantRAM1)
        _vEBus.ReadAssistantRam(ASSISTANT_ID_ESS, ESS_RAM_FLAGS);
        lastSendTime = millis();
    }

    if (!listPrinted && !_vEBus.GetAssistants().empty() && millis() - lastSendTime > 1000)
    {
        PrintAssistants();
        listPrinted = true;
    }

    delay(10);
}
