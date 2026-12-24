# Changelog

All notable changes to the VEBus library and the esphome-vebus component.
Both are released together with the same version number.
Format: [Keep a Changelog](https://keepachangelog.com), versions: [SemVer](https://semver.org).

## [2.0.0] - 2026-12-24

The Arduino library and the ESPHome component are built from one code base now.

### Breaking changes (library)
- Constructor takes the UART number instead of a `HardwareSerial`: `VEBus(1, rx, tx, re)`.
- `Setup(autostart, taskCore, taskPriority)` returns `bool`.
- All requests return `RequestResult { id, error }` (was `uint8_t id` for most of them).
- `CommandReadDeviceState()` is now `ReadDeviceState()`.
- New `RequestError::ListenOnly` (appended after `Collision`).
- `MultiPlusStatus::BatterieAh` is gone: the battery condition frame 0x70 carries the DVCC values
  from a GX device, now `ChargeVoltageLimitV`, `ChargeCurrentLimitA` and `StateOfChargePct`.
- Every queued request gets exactly one response callback; failures arrive with
  `success = false` and an `error` (`ResponseError`, `Timeout`, `Collision`, …).

### Deprecated
- `Write()` (two step write, address + data) will be removed in a later version. A Multiplus-II
  (firmware 497) rejected its RAM write frame (`0x32`) as an unknown command; the settings variant is untested.
  Use `WriteViaID()`.

### Added

- Checked assistant writes `WriteAssistantRamChecked()` and `WriteAssistantRamBits()`; assistant
  writes fail with `WriteConflict` if another master wrote the same word recently.
- `ScanAssistants()`, `GetAssistant()`, `ReadAssistantRamBlock()` (up to 6 words) and
  `AssistantName()`.
- `GetAcFrequency()` and `ForceDeviceState()` (the latter is untested on a device, equalise only
  with an explicit opt-in).
- `GetDeviceRestartCount()`.
- `SetTransmitEnabled()` pauses sending (e.g. during a firmware update) while requests stay queued;
  `IsBusActive()` tells whether the device's sync frames arrive.
- ESP-IDF support (`src/vebus_port.h`): the same sources build with Arduino-ESP32 and ESP-IDF.
- `WaitForResult()`, `ReadRAMVarInfo(address)`, `GetRamVarInfo(address)`.
- Communication task core/priority as `Setup()` parameters; single-core chips use core 0.
- `rePin = -1` for auto-direction transceivers or receive-only setups.
- Assistant RAM access with automatic scan (`ReadAssistantRam`, `WriteAssistantRam`, `SetEssSetpoint`).
  Not tested on a device yet.
- Passive observation of the assistant RAM next to another master: `GetObservedRam()` and
  `GetObservedAssistants()` decode what a GX device reads or writes, also in listen-only mode.
  Not tested on a device yet.
- Control lines standby (RJ45 pin 6) and panel detect (pin 7).
- Optional collision detection, checksum and collision counters.
- Event driven communication task (woken up when the bus is idle).
- PlatformIO `library.json` (frameworks arduino and espidf).
- Listen-only mode `SetListenOnly()` / `GetListenOnly()`: the library never transmits.
- `RequestDcInfo()` / `RequestAcInfo()` (info request frame 0x21, MK2 'F' 0/1) and
  `GetLastForeignMasterMs()` / `IsForeignMasterActive()` (another master such as a GX on the bus): a Multiplus sends its
  info frames only when asked.
- `SendBatteryVoltage()`, `SendDvccLimits()`, `SendStateOfCharge()` (experimental): the DVCC frames
  a GX device sends to a Multiplus (0x3D/0x38), byte for byte as captured.
- `SetInputCurrentLimit(amps)`: AC input current limit with the switch frame a GX device uses
  (RAM only, takes effect within a second, no EEPROM write).
- `GetReceiveDroppedCount()`; the receive list holds up to `ReceiveListMax` (32, was 10) frames and
  the receive callback runs without holding the receive lock.
- Native ESP-IDF component: `CMakeLists.txt` (`idf_component_register`) and `idf_component.yml`
  for the component manager; example `Examples/idf/VEBusBasic` (`idf.py build`).

### Fixed
- `dvcc`: the charge current and voltages are clamped to the range the device reports; a BMS
  limit above the charger maximum (e.g. 200 A) was rejected before.
- Received frames are checksum-verified; out-of-bounds accesses in the receive path.
- Charger/inverter condition (0x80: battery current, temperature, DC level) and battery condition
  (0x70) were only decoded with the byte values of one Multiplus-II 12/3000; now checked by
  structure, verified with captures of a second Multiplus-II. 0x70 was decoded as battery Ah, it
  holds charge voltage limit, charge current limit and state of charge (verified while charging).
- Broadcast values with a `VEBus` object created with `new` (as in ESPHome): DC info was reported
  without a received frame (random battery voltage/current after a boot), and after a warm restart
  (OTA, reboot) the LED and status values of the last run were still in RAM, so unchanged values
  were never reported. The first frame of each type is now always reported.
- Setting and RAM variable conversion round instead of truncating (e.g. 13.31 V was written as 13.30 V).
- Conversion follows the MK2 formula `scale * (raw + offset)`; the offset was added after scaling, so
  e.g. `InverterPeriodTime` read 256.07 instead of 0.20. Single-bit RAM variables
  (`IgnoreACInputState`, `MultiFunctionalRelayState`) now return 0 or 1.
- `ReadRAMVar` no longer adds the offset twice; signed integers are returned in `valueint32`.
- Write/info answers and timeouts are reported (no callback before).
- IDs 0xE4–0xE7 (used by Venus OS / GX devices) are skipped.
- Reading a RAM ID outside `RamVariables` (e.g. `Read((RamVariables)99)`) accessed the conversion
  table out of bounds; the answer now carries the raw value (`valueUint32` / `valueint32`).
- `Read(RamVariables*, size)` with more than one variable evaluates all values: new
  `ResponseData::valueCount` / `values[]` (`values[0]` equals the single value fields).
- Debug log of new MultiPlus status data used the LED flag (copy/paste error).
- Possible endless loop when stuffing frames of 256 bytes or more.
- Assistant RAM writes: a queued or unanswered write is no longer sent (again) to its old address
  after the assistant list was discarded (`AssistantChanged`); a write the device rejects is not
  repeated (`ResponseData::responseCode`); a restart is also detected by the start frame, the LED test, an assistant
  upload or a changed header; waiting requests time out. The header is now checked before every
  write by default (`SetAssistantValidateInterval(0)`, was never).
- A newer request replaced an older one that was already sent or queued without any callback for
  the older one; only unsent requests are replaced now and reported as `Superseded`.
- Requests got lost next to a GX device (or with several requests in a row): the next request was sent
  before the device had answered the previous one. The library now waits for the open answer, its own
  or the one of another master (also to the info requests `0x21`), for at most 200 ms.
- Collisions with a GX device: both answer the same sync frame, and the library started to send into the
  frame of the GX and destroyed it. The bus is now checked right before sending; if it is busy, the
  request waits for the next sync frame.
- The DC current of the status frame (`DcCurrentA`, ESPHome `battery_current`) was read as unsigned:
  while discharging it showed e.g. 6551.9 A instead of -1.7 A. Now positive = charging, negative = discharging.
- `MasterMultiLed::LowBattery` was false for the status byte 0x22 (seen when the device blocks charging
  because the BMS limits of a GX are missing); the raw byte is in the new field `BatteryFlags`.
- Battery current, temperature and "DC level allows inverting" were not updated while the switched-off
  device sent 0x02 instead of 0x00 in byte 12 of its 0x80 frame.
- `Setup()` returns `false` if the UART is already used by another driver or can't be set up (it took the UART
  away from its owner without a message).
- Less heap load: `Maintain()` no longer allocates memory on every call, and received frames are only copied
  if a receive callback is set (`GetReceiveDroppedCount()` stays 0 without one).
- Request ids 0xE8–0xEB (used by an MK3) are skipped like the GX ids.
- Battery condition 0x70 (charge voltage/current limit, state of charge) was only read with the value
  0x81 in byte 5, i.e. not in absorption, float or with the device switched off: the old values stayed,
  after a restart of the ESP32 they were unknown. Byte 5 is now only checked by structure.
- A received frame with a checksum of 0xFA lost a byte while destuffing, so it was not decoded
  (or an answer was reported as wrong).
- The assistant scan treats a word 0xFFFF as the end of the list instead of a record.
- Races in `NewAcInfoAvailable()`, `GetFifoSize()` and the sync handling of the communication task
  (request FIFO read without lock); uninitialized info table fields after `ReadInfo()`.
- `Read()`, `ReadInfo()`, `GetSettingInfo()` and `WriteViaID(float)` with a setting outside `Settings`
  (e.g. `(Settings)64`) accessed memory behind the conversion table; `Read()` now returns the raw value.
- A single `Read()` replaced a waiting multi read that starts with the same variable; a normal `Read()`
  of an assistant RAM ID could replace the assistant scan, which then never finished. Assistant
  requests also get their callback if listen-only mode is switched on meanwhile.
- After a sync loss > 1 s the first frame of each type is reported again, also with unchanged values.
- `MultiPlusStatus` tells which values were received: `ConditionValid`, `TempValid`,
  `BatteryConditionValid`. A low battery bit received before the first LED frame no longer reports
  empty LED data (operating mode "Off").
- Two `VEBus` instances shared one receive buffer; `GetAcInfo()` returned random values for a phase
  that was never received.

### ESPHome component

- `millis()` in a lambda of the config did not compile with ESP-IDF as soon as `vebus` was used (ambiguous call).
- `switch` `ess_disable_*` and `assistant_ram_bit` with `inverted: true`: a failed write showed the opposite
  state, and `ess_disable_*` logged "device now reports ..." on every update without a change. A failed write
  of an `ess_disable_*` switch that was never read no longer shows "off", the state stays unknown.
- `switch` `panel_detect` / `standby` with `inverted: true` on the switch: the start state was applied to the
  line without the inversion, so with a `RESTORE_...` mode the line and the switch changed at every restart. The
  default (OFF after a restart) now pulls the line of such a switch, use `restore_mode: ALWAYS_ON` to keep it open.
- `number` `charge_current` with `eeprom: false`: after a write the stored value was shown instead of the active
  one (the device returns the stored value when it is read). The written value is shown until the device restarts.
- `select` `switch_mode`: a lost switch frame, or a mode changed back within 3 s, left the select on the wrong
  mode for good. The frame is now sent again (3 times at most), then the mode of the device is shown.
- `select` `switch_mode` with `restore_value`: the stored mode was overwritten if the device was switched on more
  than about 30 s after the ESP32; it now waits for the device.
- `dvcc`: if the `other_charge_current` sensor has no value, its last known value is still subtracted (the
  Multiplus got the whole charge current limit before); shown in `dvcc_status`.
- The hub fails with an error if `uart_num` is already used by a `uart:` entry or the logger, instead of
  silently breaking that component.
- `dvcc`: the float voltage never stays above the charge voltage limit, also without `float_voltage`.
- `dvcc`: `heartbeat` is required if an input is a sensor or binary sensor (missing BMS data was not
  noticed without it); a heartbeat of `NAN` no longer counts as data.
- `dvcc`: `fallback: device_off` waits `max_age` for the first BMS data after a start of the ESP32
  (the device was switched off after 10 s); the charge current is 0 meanwhile.
- `dvcc`: restoring the operating mode is repeated until the device shows it (a lost frame left the
  inverter off); a failed write is repeated with the next `interval` instead of after `refresh`;
  changed `allow_charge` / `allow_discharge` flags act at once.
- `request_info: auto`: a GX on the bus was reported as gone for a moment again and again (two
  different clocks were compared), so info requests were sent next to it.
- Values of a device that is off or disconnected become unknown instead of staying at the last value;
  no 0 °C / 0 A right after a start next to a GX.
- Device ranges and conversion info are read again if the device was off when the ESP32 started.
- `number`: quick changes no longer show the old value for a moment (`Superseded` was taken as an error).
- `dvcc`: the operating mode it changed is restored also after a restart of the ESP32 (it stayed
  on "Charger only" / "Off" before), and the inverter is switched off again if it is switched on
  while the BMS blocks discharging.
- `binary_sensor` `bus_active`: the device's sync frames arrive (also with `listen_only`).
- `sensor` `ac_frequency` (from the `0xE4` broadcast).
- Raw assistant RAM words can be written: `number` `assistant_ram`, `switch` `assistant_ram_bit`,
  and `button` `rescan_assistants` (RAM only, record size required, off next to a GX by default).
- `ess_disable_*` set the flag again if a restart of the device lost it.
- `rx_pin`, `tx_pin` and `re_pin` are validated as GPIOs of the chip (e.g. input-only pins are
  rejected for TX and DE).
- Sending stops when an OTA update starts and before a restart, and resumes if the update fails.
- ESS flags: the word is read before every change (two switches could overwrite each other) and
  re-read on every `update_interval`; `ess_setpoint` `validate_interval` now defaults to `0s`.
- New `sensor` list `assistant_ram` (one raw assistant RAM word by `assistant_id` + `index` or by
  `ram_id`, passive from the GX traffic or with own requests) and `text_sensor` `assistants`
  (assistant records seen in the GX traffic). Not tested on a device yet.
- New polled sensors `inverter_power`, `mains_power`, `output_power` (RAM 14–16) and
  `state_of_charge` (RAM 13): all configured ones are read with one multi read per `update_interval`.
- New `number` platform: `input_current_limit` writes the AC input current limit (`IMainsLimit`),
  range taken from the device, state from the LED broadcast, optional EEPROM storage.
- New `select` platform: `switch_mode` (Off / Charger only / Inverter only / On) via `SetSwitch`,
  optional `restore_value`; new diagnostic sensor `switch_register` (raw value).
- Control lines: hub options `panel_detect_pin` / `standby_pin` (ESPHome pin schema, `inverted`
  supported) and `switch` platform `panel_detect` / `standby` (start OFF). Missing pins and GPIOs
  that collide with `rx_pin`/`tx_pin`/`re_pin` are rejected at validation.
- Hub option `collision_detection`; diagnostic sensors `checksum_errors` and `collisions`.
- `number` `charge_current`: charge current (setting `IBatBulk`), device range, RAM only by default,
  value read from the device at start and after each write.
- `switch` `ess_disable_charge` / `ess_disable_feed_in`: ESS assistant flags (AssistantRAM1 bit 0/1),
  read from the device on start, written RAM only (read-modify-write). Not tested on a device yet.
- `number` `ess_setpoint`: ESS assistant AC-in setpoint in W (read at start, refreshed
  periodically, assistant header re-checked before writing). Not tested on a device yet.
- New `text_sensor` platform: `software_version` (read once) and `device_state` (polled).
- No longer limited to ESP-IDF: `framework: type: arduino` works as well.
- CI compile tests for both frameworks and a hub-only configuration.
- New `binary_sensor`s from the LED broadcast (MK2 protocol 6.2): `charger_enabled`,
  `inverter_enabled` (switch register bit 4/5, what the device currently does), `front_switch_up`,
  `front_switch_down`, `remote_panel_detected`.
- Hub option `request_info` (`auto` default: info requests only while no GX is heard) and
  `info_interval`: without a GX the DC/AC sensors stay alive.
- `dvcc` option `method: gx_frames` (experimental): sends the GX DVCC frames (battery voltage,
  CVL/CCL/DVL/DCL, SoC) in addition; `select` `switch_mode` follows the mode the device reports.
- `ReadSerialNumber()` / `GetSerialNumber()`: VE.Bus serial number (Winmon 0x3B, not in the MK2
  document); the answer is also decoded when a GX device asks, so it works in listen-only mode.
- `text_sensor`s `serial_number` (passive next to a GX, otherwise requested), `product_id` and
  `firmware_version` (the software version split into product and version, e.g. 2605 / 497).
- `dvcc` pauses while a GX device is on the bus (both would overwrite each other), shown in `dvcc_status`.
- `dvcc`: after a restart of the Multiplus the limits are written again at once instead of after up to 60 s.
  This includes moving the front switch from I to II, which resets them although the bus stays active.
- `dvcc_status` shows the written values (e.g. 120 A for a BMS limit of 200 A), "Charging stopped: limit 0 A",
  and "Device blocks charging, switch it off and on" when the Multiplus still waits for the BMS limits of a
  removed GX.
- `dvcc` option `charge_stop_voltage`: also lowers the absorption and float voltage while charging is
  stopped (BMS blocks charging, limit 0 A, missing BMS data). With a charge current of 0 A alone a
  Multiplus-II kept charging with 1-2 A. Needs `float_voltage`.
- `dvcc` option `other_charge_current`: the current of other chargers (DC-DC, solar) is subtracted
  from the charge current limit, like a GX does.
- Hub option `dvcc`: DVCC without a GX device - charge voltage/current from fixed values or
  sensors (e.g. a BMS), BMS allow-to-charge/discharge, heartbeat with fallback; documented
  settings, RAM only; `text_sensor` `dvcc_status`.
- `panel_detect_pin` / `standby_pin` accept any ESPHome output pin, also on an I/O expander
  (e.g. PCA9554); the component switches the control lines itself.
- `number` `input_current_limit` / `charge_current`: EEPROM write limit `eeprom_min_interval`
  (default 1 h): changes in between go to RAM at once, the last value is stored when it ends.
- `number` `input_current_limit`: option `method: panel` sets the limit like a GX device
  (switch frame 0x3F, RAM only, confirmed by the LED broadcast); default `method: setting`.
- New `text_sensor` `operating_mode` (Off / Charger only / Inverter only / On) from bits 0/1 of the
  switch register in the LED broadcast; passive, so it also works with `listen_only`.
- Sensor `battery_ah` replaced by `charge_voltage_limit`, `charge_current_limit` and
  `bms_state_of_charge` (the value was the SoC from the GX, not Ah); `battery_ah` is rejected
  with a hint.
- Hub option `listen_only`: the component never transmits (passive sniffer next to a GX device);
  entities that send requests and the control line pins are rejected at validation.
- Hub option `dump_frames`: every received frame (raw hex, sync frames excluded) is logged with tag
  `vebus.frame`; new diagnostic sensor `dropped_frames`.
- No deprecation warnings with ESPHome 2026.11: entity names in log messages use
  `get_log_name()` (`get_name()` is removed in ESPHome 2027.5.0); older versions keep working.
