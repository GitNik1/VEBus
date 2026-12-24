# VEBus
Victron VE.Bus (MK3 protocol) library for the ESP32 family (not for AVR, the library uses std::vector and FreeRTOS).
The same sources build with **Arduino-ESP32** and plain **ESP-IDF** (all platform code is in `src/vebus_port.h`).

> [!WARNING]
> **Private hobby project, no warranty.** Use it at your own risk: wrong settings can damage the
> inverter, the battery or connected devices. This project is not affiliated with or endorsed by
> Victron Energy.

> [!IMPORTANT]
> **Single unit systems only.** Parallel and three-phase systems (several devices on one VE.Bus)
> are currently not supported, see [Supported devices](#supported-devices-with-value-interpretations).

## Supported features
✅ tested on a device · 🧪 implemented, not tested on a device yet · ❌ not supported

| Feature | Functions | Status |
|---------|-----------|:------:|
| **Read** | | |
| Battery voltage, charge and discharge current | `GetDcInfo()` | ✅ |
| AC input and output: voltage, current | `GetAcInfo()` | ✅ |
| AC frequency | `GetAcFrequency()` | ✅ |
| Battery current, temperature | `GetMultiPlusStatus()` | ✅ |
| LEDs, switch register, active input current limit | `GetMasterMultiLed()` | ✅ |
| Charge limits and SoC a GX device sends (DVCC) | `GetMultiPlusStatus()` | ✅ |
| RAM variables | `Read()` | ✅ |
| Up to 6 RAM variables in one request | `Read(variables, size)` | 🧪 |
| Settings and their range | `Read()`, `ReadInfo()` | ✅ |
| Software version, serial number, device state | `ReadSoftwareVersion()`, `ReadSerialNumber()`, `ReadDeviceState()` | ✅ |
| **Write** | | |
| Operating mode (off, charger only, inverter only, on) | `SetSwitch()` | ✅ |
| Settings in RAM, e.g. input current limit, charge current, absorption and float voltage | `WriteViaID()` | ✅ |
| Settings in EEPROM | `WriteViaID(…, true)` | 🧪 |
| RAM variables | `WriteViaID()` | 🧪 |
| Input current limit like a GX device | `SetInputCurrentLimit()` | ✅ |
| Force a charger state | `ForceDeviceState()` | 🧪 |
| **ESS and other assistants** | | |
| ESS setpoint | `SetEssSetpoint()` | 🧪 |
| Read and write assistant RAM | `ReadAssistantRam()`, `WriteAssistantRam()` | 🧪 |
| See what a GX device reads and writes there | `GetObservedRam()`, `GetObservedAssistants()` | 🧪 |
| **Operation** | | |
| Without a GX device | `RequestDcInfo()`, `RequestAcInfo()` | ✅ |
| Next to a GX device, listening only | `SetListenOnly()` | ✅ |
| Next to a GX device, with own requests | | ✅ ¹ |
| Send BMS limits like a GX device | `SendDvccLimits()`, `SendBatteryVoltage()`, `SendStateOfCharge()` | 🧪 |
| Control lines standby and panel detect | `SetStandby()`, `SetPanelDetect()` | 🧪 |
| Collision detection | `SetCollisionDetection()` | 🧪 |
| **Systems** | | |
| Single unit | | ✅ |
| Parallel, split-phase and three-phase systems | | ❌ |

¹ Rarely both send at the same time and a frame is lost (up to 4 damaged GX frames in 10 minutes).

Tested with one Multiplus-II 12/3000 (firmware 497) and an ESP32, using the
[ESPHome component](https://github.com/GitNik1/esphome-vebus) with ESP-IDF. The Arduino examples and the
ESP-IDF example (ESP32, ESP32-C3) are compile-tested only.

## Built With
* [Arduino IDE 2.3.2]
* [PlatformIO]
* [Visual Studio 2022 and visual micro]

## Dependencies
* Arduino: arduino-esp32 >= 2.0.8 (RS485 half duplex mode of the UART driver)
* ESP-IDF: 5.x, as a native IDF component (see [ESP-IDF](#esp-idf)) or with PlatformIO `framework = espidf`
* An [ESPHome component](https://github.com/GitNik1/esphome-vebus) based on this library is available as well.

Arduino:

```cpp
//uart number, RX pin, TX pin, DE/RE pin (-1 for an auto-direction transceiver)
VEBus _vEBus(1, RS485_RX_PIN, RS485_TX_PIN, RS485_EN_PIN);

void setup()
{
    _vEBus.Setup();   //optional: Setup(autostart, taskCore, taskPriority)
}

void loop()
{
    _vEBus.Maintain();
}
```

### ESP-IDF
The repository is an ESP-IDF component (`CMakeLists.txt`, `idf_component.yml`). Add it with the
component manager in `main/idf_component.yml`:

```yaml
dependencies:
  vebus:
    git: https://github.com/GitNik1/VEBus.git
    version: v2.0.0
```

```cpp
#include "VEBus.h"

extern "C" void app_main(void)
{
    static VEBus vebus(1, RS485_RX_PIN, RS485_TX_PIN, RS485_EN_PIN);
    vebus.Setup();
    while (true)
    {
        vebus.Maintain();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

The complete example is [`Examples/idf/VEBusBasic`](Examples/idf/VEBusBasic) (`idf.py build`).
For a local copy of the repository use a component directory named `vebus` whose `CMakeLists.txt`
includes the one of this repository (ESP-IDF names a local component after its directory) – the
example does exactly that in `components/vebus`.

Without Arduino the library uses the native IDF APIs: UART driver in RS485 half duplex mode (DE/RE
via RTS), the UART event queue for the bus idle wake-up, `esp_timer` and `gpio`. Library messages go
to `esp_log` with tag `vebus` at debug level.

## Getting Started
This is a sample guide for setting up your project locally.

### Hardware
* ESP32 Board
* RS485 IC

The RS485 IC can be a MAX485 or MAX13487E

> [!TIP]
> For a simple start (PlugAndPlay) you can use an esp32 arduino board with integrated RS485
> [LILYGO T-CAN485](https://a.aliexpress.com/_EzyFDFB)

#### VE.Bus RJ45 pinout
Pin assignment of the VE.Bus socket, taken from the Victron VE BBB cape schematic
([VE_BBB_Cape_v0.80_released.pdf](https://github.com/victronenergy/venusgx-hardware/blob/master/VE_BBB_Cape_v0.80_released.pdf), sheet 2)
and the Victron document "Interfacing with VE.Bus products – MK2 Protocol".

| Pin | Name | Function | Connect |
|-----|------|----------|---------|
| 1 | NC | not used | open |
| 2 | V+ | supply from the inverter (~12 V, max. ~700 mW) | optional |
| 3 | GND | ground (= battery minus of the inverter) | yes |
| 4 | A | RS485 A / D+ | yes |
| 5 | B | RS485 B / D- | yes |
| 6 | STB | Standby | **open** (or MOSFET, see [control lines](#control-lines-standby-and-panel-detect)) |
| 7 | PD | Panel detect | **open** (or MOSFET, see [control lines](#control-lines-standby-and-panel-detect)) |
| 8 | NC | not used | open |

> [!WARNING]
> Pin 6 and 7 may only be left open or pulled to GND (open drain), never drive a voltage on them.
> If pin 7 (panel detect) is pulled to GND, the inverter assumes a remote panel is connected and
> will not switch on with its front switch until it receives an "on" or "charger only" command.

#### RS485 hardware notes
* **The bus must stay high impedance (> 100 kΩ).** Otherwise the connected Victron device switches off.
  Remove the 120 Ω termination and any low value pull-up/pull-down resistors on A/B (common on MAX485 modules).
  Victron itself uses 120 kΩ bias resistors (A to VCC, B to GND).
* Victron uses 10 Ω pulse-proof resistors in series with A and B. Together with a TVS diode for RS485
  (e.g. SM712) this protects the transceiver against surges and ESD.
* **VE.Bus is not galvanically isolated on the MultiPlus/Quattro.** GND (pin 3) is battery minus.
  Do not connect the ESP32 to VE.Bus and USB of a PC (or a mains powered supply with protective earth)
  at the same time without isolation. For permanent installations an isolated transceiver is recommended,
  e.g. ADM2587E (integrated isolated DC/DC):

| ADM2587E | Connect to |
|----------|-----------|
| RxD | ESP32 RX pin |
| TxD | ESP32 TX pin |
| DE | rePin of the library (RTS, switched automatically in RS485 mode) |
| /RE | GND (receiver always on, allows collision detection) |
| A + Y | RJ45 pin 4 |
| B + Z | RJ45 pin 5 |
| GND2 | RJ45 pin 3 |

#### Timing and collision detection
The Multiplus sends a sync frame every 20 ms. The library sends its frames directly after the sync frame,
one request at a time: the next one waits for the answer (at most 200 ms), also for the answer to a request of a GX device.
Right before sending it checks that nobody else (e.g. a GX device) is already sending; otherwise it waits for the next sync frame.
The communication task is woken up by the UART as soon as the bus has been idle for 2 symbols
after received data (similar to the BUSFREE signal of the Victron MK3 interface).

Core and priority of the communication task can be passed to `Setup(autostart, taskCore, taskPriority)`.
The defaults can be changed with build flags (a `#define` in the sketch does not reach the library source).
On single core chips (ESP32-C3/S2/C6/H2) core 0 is used. PlatformIO example, defaults shown:

```ruby
build_flags = -DVEBUS_TASK_CORE=1 -DVEBUS_TASK_PRIORITY=10
```

If the receiver of the RS485 IC is always enabled (/RE on GND), collision detection can be enabled.
Do not enable it on boards where /RE is switched together with DE (MAX485 modules, LilyGo T-CAN485).

```ruby
_vEBus.SetCollisionDetection(true);
...
Serial.printf("collisions: %u, checksum errors: %u\n", _vEBus.GetCollisionCount(), _vEBus.GetChecksumErrorCount());
```

As a passive listener next to a GX device (or another master) the library must never transmit.
In listen-only mode all requests return `RequestError::ListenOnly`, `SetSwitch()` is dropped,
nothing is sent on a sync frame and the control lines are not pulled. The broadcast values and the
receive callback keep working. Frames the receive callback could not take in time (more than
`VEBus::ReceiveListMax` between two `Maintain()` calls) are counted (always 0 without a callback):

```ruby
_vEBus.SetListenOnly(true);
...
Serial.printf("dropped frames: %u\n", _vEBus.GetReceiveDroppedCount());
```

To pause sending only for a while, e.g. during a firmware update, use `SetTransmitEnabled(false)`.
It returns after a frame that is being sent has left the UART. Requests are still accepted; once
transmitting is enabled again the reads and the newest switch command / input current limit are
sent, while other writes that waited are dropped (`Timeout`). `IsBusActive()` is true while
the sync frames of the device arrive (every 20 ms; by default within the last second).

```ruby
_vEBus.SetTransmitEnabled(false);  // before the update
...
_vEBus.SetTransmitEnabled(true);   // if it was aborted
```

### Software

There are a few examples to get you started with the library

* [ReadWriteSettings](https://github.com/GitNik1/VEBus/tree/master/Examples/ReadWriteSettings)
This example is a minimized program for reading out some settings on a Multiplus-II 12/3000

* [VebusSniffer](https://github.com/GitNik1/VEBus/tree/master/Examples/VebusSniffer)
This example can be used to listen to all traffic on the VE.BUS.

* [ReadAllVariableInfos](https://github.com/GitNik1/VEBus/tree/master/Examples/ReadAllVariableInfos)
This example can be used to read all variable information. This is necessary to interpret the value sent by the VE.BUS device.
If you have a device, it is not in the library. Send me the serial output to integrate the new device.

* [EssSetpoint](https://github.com/GitNik1/VEBus/tree/master/Examples/EssSetpoint)
This example writes the ESS setpoint (ESS mode 3) and prints the found assistant RAM records.
Please send me the printed assistant list if it contains unknown assistant IDs.

* [RemoteSwitch](https://github.com/GitNik1/VEBus/tree/master/Examples/RemoteSwitch)
This example switches the device on/off like a Digital Multi Control (panel detect, standby and switch commands).

* [idf/VEBusBasic](https://github.com/GitNik1/VEBus/tree/master/Examples/idf/VEBusBasic)
ESP-IDF project (no Arduino): logs DC, LED and AC values every 5 s.

## Function descriptions
* [Callback for received messages](https://github.com/GitNik1/VEBus?tab=readme-ov-file#callback-for-received-messages)
* [Callback for response messages](https://github.com/GitNik1/VEBus?tab=readme-ov-file#callback-for-response-messages)
* [Write a value to Multiplus](https://github.com/GitNik1/VEBus?tab=readme-ov-file#write-a-value-to-multiplus)
* [Assistant RAM (ESS setpoint)](https://github.com/GitNik1/VEBus?tab=readme-ov-file#assistant-ram-ess-setpoint)
* [Read a value to Multiplus](https://github.com/GitNik1/VEBus?tab=readme-ov-file#read-a-value-to-multiplus)
### Callback for received messages
```ruby
void SetReceiveCallback(std::function<void(std::vector<uint8_t>& buffer)> cb);
```
To parse all received messages, the callback can be used as follows

*.ino
```ruby
void Receive(std::vector<uint8_t>& buffer)
{
    _vEBus.DestuffingFAtoFF(buffer);
    Serial.printf("Res: ");
    for (uint32_t j = 0; j < buffer.size(); j++) Serial.printf("%02X ", buffer[j]);
    Serial.println();
}

void setup()
{
	_vEBus.SetReceiveCallback(Receive);
}
```
> [!TIP]
> If you don't want to see some messages, you can skip them using a blacklist or use the whitelist to see specific messages.
```ruby
VEBus::Blacklist _blacklist[] = { {.value = 0xE4, .at = 4}, {.value = 0x55, .at = 4} };

void setup()
{
	_vEBus.SetReceiveCallback(Receive, _blacklist, sizeofarray(_blacklist));
}
```

### Callback for response messages
```cpp
void SetResponseCallback(std::function<void(ResponseData&)> cb);
```
Every request returns a `RequestResult { id, error }`. `error == Success` means the request was queued.
**Every queued request gets exactly one response callback** with the same `id`:
`success == true` with the value, or `success == false` with an `error`
(`ResponseError`, `Timeout`, `Collision`, `AssistantNotFound`, `OutsideUpperRange`).

*.ino
```cpp
VEBus::RequestResult request;

void Response(VEBus::ResponseData& data)
{
    if (data.id != request.id) return;
    if (!data.success) { Serial.printf("request %d failed, error %d\n", data.id, data.error); return; }
    Serial.printf("value %.1f\n", data.valueFloat);
}

void setup()
{
    _vEBus.SetResponseCallback(Response);
    _vEBus.Setup();
}
```

### Waiting for a result (blocking)
```cpp
ResponseData WaitForResult(RequestResult request, uint32_t timeoutMs = 1000);
```
Pumps `Maintain()` until the answer arrives. Call it from the task that calls `Maintain()`, never from a callback.

```cpp
auto result = _vEBus.WaitForResult(_vEBus.Read(Settings::IMainsLimit), 2000);
if (result.success) Serial.printf("input current limit %.1f A\n", result.valueFloat);
```

### Write a value to Multiplus
```cpp
RequestResult WriteViaID(RamVariables variable, int16_t rawValue, bool eeprom = false);
RequestResult WriteViaID(RamVariables variable, uint16_t rawValue, bool eeprom = false);
RequestResult WriteViaID(RamVariables variable, float value, bool eeprom = false);

RequestResult WriteViaID(Settings setting, int16_t rawValue, bool eeprom = false);
RequestResult WriteViaID(Settings setting, uint16_t rawValue, bool eeprom = false);
RequestResult WriteViaID(Settings setting, float value, bool eeprom = false);
```
To write a value, you have three ways to send it.
You can store a value to a non-volatile memory. To do this you need to set the eeprom true
> [!CAUTION]
> Be careful when repeatedly writing EEPROM (loop)
> EEPROM writes are limited

The float variants convert with the scale/offset table (rounded to the nearest raw step) and check
settings against their minimum/maximum (`OutsideLowerRange`/`OutsideUpperRange`).

* library supported device with value interpretations

*.ino
```cpp
void loop()
{
	if(dataToWrite == true)
	{
		_vEBus.WriteViaID(Settings::IMainsLimit, 7.2f); //set 7.2A
	}
}
```

* no library supported device with value interpretations

*.ino
```cpp
void setup()
{
	_vEBus.ReadInfo(Settings::IMainsLimit);
}

void loop()
{
	if(dataToWrite == true)
	{
		_vEBus.WriteViaID(Settings::IMainsLimit, 7.2f); //set 7.2A
	}
}
```

* raw without value interpretations

*.ino
```cpp
void loop()
{
	if(dataToWrite == true)
	{
		_vEBus.WriteViaID(Settings::IMainsLimit, (uint16_t)72); //set 7.2A
	}
}
```

### Read a value to Multiplus
```cpp
RequestResult Read(RamVariables variable);
RequestResult Read(RamVariables* variables, uint8_t size); // up to 6 in one request
RequestResult Read(Settings setting);
RequestResult ReadInfo(RamVariables variable);
RequestResult ReadInfo(Settings setting);
RequestResult ReadRAMVarInfo(uint8_t address);
RequestResult ReadSoftwareVersion();
RequestResult ReadDeviceState();
RequestResult ReadSerialNumber();                     // Winmon 0x3B (not in the MK2 document)
size_t GetSerialNumber(char* buffer, size_t size);    // also decoded from a GX device's request
```
To read a value

*.ino
```cpp
void loop()
{
	if(dataToRead == true)
	{
		VEBus::RequestResult request = _vEBus.Read(Settings::IMainsLimit);
	}
}
```

`ReadInfo()` updates the conversion table, read it with `GetRamVarInfo()` / `GetSettingInfo()`. For RAM IDs
outside this table (from 20 on, e.g. assistant RAM from 128 on) `ReadRAMVarInfo()` only reports success or an
error; scale and offset are only printed in the log (`LogLevel::Debug`).

Up to 6 RAM variables can be read with **one** request. The values come from the same moment and
are in `ResponseData::values[0 … valueCount-1]` in request order (`values[0]` is also in the
single value fields):

```cpp
RamVariables power[] = { RamVariables::InverterPower, RamVariables::InverterPower2, RamVariables::OutputPower };
VEBus::RequestResult request = _vEBus.Read(power, 3);
// in the response callback:
for (uint8_t i = 0; i < responseData.valueCount; i++)
	Serial.printf("RAM %d = %.0f\n", responseData.values[i].address, responseData.values[i].valueFloat);
```

RAM IDs that are not in `RamVariables` (0–19) can be read by casting the ID. There is no
conversion info for them, so the answer carries the **raw value** (`valueUint32` unsigned,
`valueint32` signed, `dataType = signedInteger`). Writing them works with the raw overloads only
(the float overload returns `ConvertError`):

```cpp
VEBus::RequestResult request = _vEBus.Read((RamVariables)99);
_vEBus.WriteViaID((RamVariables)99, (int16_t)5);
```

### Assistant RAM (ESS setpoint)
Assistants like ESS store their values in the assistant RAM starting at RAM ID 128
(Victron "ESS mode 2 and 3", 3.6.2). Each assistant record starts with an ID_Size word 0xZZZY
(ZZZ = assistant ID, Y = number of following AssistantRAM words). **The address of an assistant is
not fixed**, it depends on the installed assistants and their order.

The library finds the address automatically. If an assistant ID is not known yet, the records are scanned
(one word per request, only until the ID is found) and the request is sent afterwards with the same id.

> [!WARNING]
> Reading and writing the assistant RAM (including `SetEssSetpoint()`) is **not tested on a device yet**.
> Start with a small setpoint and check the effect and the sign on your system.

```ruby
VEBus::RequestResult SetEssSetpoint(int16_t watts);   // ESS AssistantRAM0
VEBus::RequestResult ReadAssistantRam(uint16_t assistantId, uint8_t index);
VEBus::RequestResult WriteAssistantRam(uint16_t assistantId, uint8_t index, int16_t rawValue, bool eeprom = false);

// checked writes, RAM only: the header is read right before, the record size can be required
VEBus::RequestResult WriteAssistantRamChecked(uint16_t assistantId, uint8_t index, int16_t rawValue,
    uint8_t expectedSize = 0, uint8_t instance = 0, bool onlyWithoutOtherMaster = false);
// change single bits (read-modify-write in one request, one callback)
VEBus::RequestResult WriteAssistantRamBits(uint16_t assistantId, uint8_t index, uint16_t mask, uint16_t bits,
    uint8_t expectedSize = 0, uint8_t instance = 0, bool onlyWithoutOtherMaster = false);

// up to 6 words in one request; all assistant records
VEBus::RequestResult ReadAssistantRamBlock(uint16_t assistantId, uint8_t index, uint8_t count, uint8_t instance = 0);
VEBus::RequestResult ScanAssistants();           // valueUint32 = number of records
bool GetAssistant(uint16_t assistantId, AssistantRecord& record, uint8_t instance = 0);
static const char* AssistantName(uint16_t assistantId);
```

**Writing next to a GX device:** if another master wrote the same RAM ID within the last 60 s,
assistant writes fail with `WriteConflict` (`SetAssistantConflictWindow(ms)`, 0 = off). This only
detects what the other master has already written.

| Assistant | ID | AssistantRAM |
|-----------|----|--------------|
| HUB4 | 3 | 0 = setpoint (W), 1 = flags |
| ESS | 5 | 0 = AC-in setpoint (W, signed, see below), 1 = bit0 disable charge, bit1 disable feed-in |

Other assistant IDs exist (e.g. 9, 0x880, 0xA have been seen) but are not documented by Victron.

**Sign of the ESS setpoint:** written directly over VE.Bus (as this library does, like an MK3) the sign is
reversed compared to the GX/Modbus grid setpoint: **negative = import from the grid (charge),
positive = feed-in to the grid (discharge)** (Victron "ESS mode 2 and 3"). Start with a small value
and check it on your system.

The result is reported by the response callback. Failed requests have `success = false` and an `error`:
`AssistantNotFound`, `OutsideUpperRange` (index >= size), `ResponseError`, `Timeout`,
`AssistantChanged`, `Superseded` or `WriteConflict`.

```ruby
void Response(VEBus::ResponseData& data)
{
    if (!data.success) Serial.printf("id %d failed, error %d\n", data.id, data.error);
}

void loop()
{
    _vEBus.Maintain();
    if (millis() - lastSendTime > 5000)
    {
        _vEBus.SetEssSetpoint(-200);   // negative = import 200 W from the grid
        lastSendTime = millis();
    }
}
```

#### Listening to a GX device
Next to a GX device (or another master) the library also sees which assistant RAM words that master
reads or writes and what the multi answers. This needs only the RX line and works in listen-only
mode. It only shows what the other master accesses; a Venus OS GX reads the ESS words.

```ruby
uint16_t raw; uint32_t ageMs;
if (_vEBus.GetObservedRam(133, raw, ageMs)) Serial.printf("RAM 133 = 0x%04X, %u ms old\n", raw, ageMs);

bool complete;
for (auto& record : _vEBus.GetObservedAssistants(&complete))
    Serial.printf("assistant %u at RAM %u, %u words\n", record.id, record.header, record.size);
```

The observed values are discarded after a sync loss > 1 s.

The assistant list is discarded and rebuilt on the next request
* after a VE.Bus sync loss > 1 s (device restart, e.g. after a configuration change)
* after an error answer to an assistant request (a read is rescanned and retried once, a write is
  never repeated; `responseCode` holds the code of the device)
* after the start frame or LED test of a restarting device, an assistant upload (commands 0x58..0x5F) or a changed
  header read by another master
* with `InvalidateAssistants()`

Assistant requests that are queued or unanswered when the list is discarded fail with
`AssistantChanged`; their frames are not sent (again).

> [!NOTE]
> By default the header of an assistant is checked before every write (one additional read).
> `SetAssistantValidateInterval(ms)` changes this (`-1` = never, not recommended: without a detected
> restart a write could reach the wrong RAM ID).

A write that was sent but not answered is not sent again; it fails with `Timeout`.
`GetDeviceRestartCount()` counts the detected restarts of the device. Results of assistant requests
are always reported from `Maintain()`, never from inside the request function.

> [!NOTE]
> Response callbacks of assistant requests run while the library holds its assistant lock: keep
> them short and never call `WaitForResult()` inside a callback.

A request that is replaced by a newer one to the same address (reads: the same variables) before it
was sent is reported with `Superseded`, so every queued request gets exactly one callback.

Only the device with address 0 (master / L1) is supported. The VE.Bus address of other devices
in parallel or three-phase systems is not known yet.

### Charger state and AC frequency

```ruby
_vEBus.ForceDeviceState(CommandDeviceState::ForceToFloat);   // or ForceToAbsorption
float hz = _vEBus.GetAcFrequency();                          // 0 if unknown
```

> [!WARNING]
> `ForceDeviceState()` follows the MK2 protocol document but has **not been tested on a device**.
> Equalise applies a raised charge voltage - never use it with lithium batteries. It is rejected
> unless `allowEqualise` is passed as second argument.

### Control lines (standby and panel detect)
Optional control of RJ45 pin 6 (standby) and pin 7 (panel detect), as described in the Victron document
"Interfacing with VE.Bus products – MK2 Protocol":
* **Panel detect to GND:** the device assumes a remote panel is connected and does not switch on with its
  front switch until it receives a switch command (`SetSwitch(ChargerInverter)` or `SetSwitch(ChargerOnly)`).
* **Standby to GND:** enables the power of the device while panel detect is low.

The lines may only be left open or pulled to VE.Bus GND. **Never connect a GPIO directly.**
Use a MOSFET like Victron (BSS123, 100 Ω in series to the line, 10 kΩ gate pull-down so the line stays open
while the ESP32 boots). With an isolated RS485 transceiver use an optocoupler, because the ESP32 GND is not VE.Bus GND.

```ruby
_vEBus.SetPanelDetectPin(32);          // GPIO HIGH = line pulled to GND (activeHigh = true)
_vEBus.SetStandbyPin(33);
_vEBus.Setup();

_vEBus.SetStandby(true);
_vEBus.SetPanelDetect(true);
_vEBus.SetSwitch(SwitchState::ChargerInverter);   // switch on
...
_vEBus.SetSwitch(SwitchState::Sleep);             // switch off
_vEBus.SetPanelDetect(false);                     // back to the front switch
_vEBus.SetStandby(false);
```

The AC input current limit can be set the way a GX device does it, with the same switch frame
(`3F C0 71 <limit>`, captured from a Cerbo GX). It takes effect within a second, is kept in RAM only
(no EEPROM write) and has no response; the LED broadcast shows the new limit
(`GetMasterMultiLed().ActualInputCurrentLimitA`). `WriteViaID(Settings::IMainsLimit, …)` changes the
setting instead (optionally in EEPROM).

```ruby
_vEBus.SetInputCurrentLimit(3.0f);   // 3.0 A on the AC input
```

`SetSwitch()` also works without the control lines, but then the front switch keeps working as well.

## Supported devices with value interpretations
- [X] Multiplus-II 12/3000

**System types**
- [X] Single unit (one device on the VE.Bus)
- [ ] Parallel systems (several devices on one phase) – not supported
- [ ] Three-phase / split-phase systems – not supported

In systems with several devices all requests (read/write, assistant RAM, switch) reach only the
device with VE.Bus address 0 (master / L1); the addresses of the other devices are not known yet.
The AC info frames of all phases are received and kept per phase (`GetAcInfo(phase)`), but this is
not tested with more than one device.

## To do lists
- [ ] add more integrated devices

## Known issues
- [ ] `Write()` (two step write) will be removed in a later version; a Multiplus-II (firmware 497) rejected its RAM write frame as an unknown command. Use `WriteViaID()` instead.
- [ ] extract more GX commands

## Changes in 2.0 (API)
* Constructor takes the UART number instead of a `HardwareSerial`: `VEBus(1, rx, tx, re)`.
* `Setup(autostart, taskCore, taskPriority)` returns `bool`.
* All requests return `RequestResult` (was `uint8_t id` for most of them), `CommandReadDeviceState()` is now `ReadDeviceState()`.
* Every request gets exactly one response callback, failures with `success = false` and an `error`.
* New: `WaitForResult()`, `ReadRAMVarInfo(address)`, `GetRamVarInfo(address)`, ESP-IDF support.

## License

This project is licensed under the GNU General Public License v3.0 or later - see the [LICENSE](LICENSE) file for details.

If you want to use the library in a product without publishing its source code, please contact the author about a
separate commercial license by opening an [issue](https://github.com/GitNik1/VEBus/issues).

## Acknowledgments

* [Hadmut] (https://www.mikrocontroller.net/topic/561834)
* [pv-baxi] (https://github.com/pv-baxi/esp32ess)