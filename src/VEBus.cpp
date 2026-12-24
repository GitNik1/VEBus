/*
 Name:		VEBus.cpp
 Created:	07.02.2024 20:07:36
 Author:	nriedle
*/

#include "VEBus.h"
#include <algorithm>
#include <cstdlib>
#include <cmath>

namespace
{
//Lock order: _semaphoreAssistant before _semaphoreDataFifo
class AssistantLock
{
public:
	AssistantLock(SemaphoreHandle_t semaphore) : _semaphore(semaphore) { xSemaphoreTakeRecursive(_semaphore, portMAX_DELAY); }
	~AssistantLock() { release(); }
	AssistantLock(const AssistantLock&) = delete;
	AssistantLock& operator=(const AssistantLock&) = delete;
	//gives the lock back before the end of the scope
	void release()
	{
		if (_held) xSemaphoreGiveRecursive(_semaphore);
		_held = false;
	}
private:
	SemaphoreHandle_t _semaphore;
	bool _held = true;
};

//Holds a (not recursive) mutex until the end of the scope
class MutexLock
{
public:
	MutexLock(SemaphoreHandle_t semaphore) : _semaphore(semaphore) { xSemaphoreTake(_semaphore, portMAX_DELAY); }
	~MutexLock() { xSemaphoreGive(_semaphore); }
	MutexLock(const MutexLock&) = delete;
	MutexLock& operator=(const MutexLock&) = delete;
private:
	SemaphoreHandle_t _semaphore;
};
}

//vebusMillis() for a "last seen" time where 0 means never
static uint32_t seenNow()
{
	uint32_t now = vebusMillis();
	return now ? now : 1;
}

//Runs on core VEBUS_TASK_CORE
//The task sleeps until the UART reports received data followed by an idle
//time of 2 symbols (RX timeout, see Setup()). This is the software
//equivalent of the BUSFREE signal in the Victron MK3 interface.
void communication_task(void* handler_args)
{
	auto mk3Instance = static_cast<VEBus*>(handler_args);

	while (!mk3Instance->_taskShouldExit.load())
	{
		//Timeout so that Start/StopCommunication is handled without traffic
		mk3Instance->_serial.waitForData(10);
		mk3Instance->commandHandling();
	}

	mk3Instance->_taskRunning = false;
	vTaskDelete(NULL);
}

VEBus::VEBus(int uartNum, int8_t rxPin, int8_t txPin, int8_t rePin) :
	_uartNum(uartNum),
	_rxPin(rxPin),
	_txPin(txPin),
	_rePin(rePin)
{
	_semaphoreDataFifo = xSemaphoreCreateMutex();
	_semaphoreStatus = xSemaphoreCreateMutex();
	_semaphoreReceiveData = xSemaphoreCreateMutex();
	_semaphoreAssistant = xSemaphoreCreateRecursiveMutex();
	SetResponseCallback([this](ResponseData&) {});
	_dataFifo.reserve(10);
	_receiveBufferList.reserve(10);
}

VEBus::~VEBus()
{
	//Stop the communication task before the UART and the members go away
	if (_taskHandle != NULL)
	{
		_taskShouldExit = true;
		for (int i = 0; (i < 100) && _taskRunning.load(); i++) vTaskDelay(pdMS_TO_TICKS(2));
		_taskHandle = NULL;
	}
	_serial.end();
}

bool VEBus::Setup(bool autostart, int taskCore, int taskPriority)
{
	if (!_serial.begin(_uartNum, _rxPin, _txPin, _rePin, VEBUS_BAUD))
	{
		_log.println("VEBus: UART could not be set up (used by another driver?)");
		return false;
	}

	if (taskCore < 0) taskCore = VEBUS_TASK_CORE;
	if (taskPriority < 0) taskPriority = VEBUS_TASK_PRIORITY;
	//Single core chips (ESP32-C3/S2/C6/H2) only have core 0
	if (taskCore >= portNUM_PROCESSORS) taskCore = 0;

	if (autostart) StartCommunication();

	_taskShouldExit = false;
	_taskRunning = true;
	if (xTaskCreatePinnedToCore(communication_task, "vebus_task", 4096, this, taskPriority, &_taskHandle, taskCore) != pdPASS)
	{
		_taskRunning = false;
		_taskHandle = NULL;
		_log.println("VEBus: communication task could not be created");
		return false;
	}
	_serial.setNotifyTask(_taskHandle);
	return true;
}

void VEBus::Maintain()
{
	logging();
	handleAssistantReset();   //before answers can queue requests with stale addresses
	garbageCollector();
	checkResponseMessage();
	checkAssistantSync();
	checkAssistantPendingTimeout();
	drainFailedNotifications();
	drainAssistantResults();

	//Take the frames under the lock, call the callback without it: a slow
	//callback (e.g. logging) must not block the communication task
	std::vector<std::vector<uint8_t>> frames;
	{
		MutexLock lock(_semaphoreReceiveData);
		if (!_receiveBufferList.empty())
		{
			frames.swap(_receiveBufferList);
			_receiveBufferList.reserve(10);
		}
	}

	if (!_receiveCbSet) return;
	for (auto& frame : frames) _onReceiveCb(frame);
}

VEBus::ResponseData VEBus::WaitForResult(RequestResult request, uint32_t timeoutMs)
{
	ResponseData result;
	result.id = request.id;
	result.success = false;
	result.error = request.error;
	if (request.error != RequestError::Success) return result;

	_waitId = request.id;
	_waitDone = false;
	uint32_t start = vebusMillis();
	while (!_waitDone && (vebusMillis() - start < timeoutMs))
	{
		Maintain();
		if (!_waitDone) vTaskDelay(pdMS_TO_TICKS(1));
	}
	_waitId = 0;

	if (_waitDone) return _waitResult;
	result.error = RequestError::Timeout;
	return result;
}

VEBus::RequestResult VEBus::queueRequest(Data& data, bool updateIfExist)
{
	if (_listenOnly) return { 0, RequestError::ListenOnly };
	const uint8_t id = data.id;
	addOrUpdateFifo(std::move(data), updateIfExist);
	return { id, RequestError::Success };
}

bool VEBus::prepareRequest(Data& data, uint8_t command, uint8_t address, uint8_t expectedResponseCode)
{
	data.responseExpected = true;
	data.command = command;
	data.address = address;
	data.expectedResponseCode = expectedResponseCode;
	return getNextFreeId_1(data.id);
}

VEBus::RequestResult VEBus::queueWriteViaID(uint8_t command, uint8_t address, uint16_t rawValue, bool eeprom)
{
	Data data;
	const uint8_t expectedResponseCode = (command == WinmonCommand::WriteRAMVar) ? 0x87 : 0x88;
	if (!prepareRequest(data, command, address, expectedResponseCode)) return { 0, RequestError::FifoFull };
	prepareCommandWriteViaID(data.requestData, data.id, command, address, rawValue, eeprom ? StorageType::Eeprom : StorageType::NoEeprom);
	return queueRequest(data);
}

//All response callbacks go through here (maintenance context only)
void VEBus::dispatchResponse(ResponseData& responseData)
{
	if ((_waitId != 0) && (responseData.id == _waitId))
	{
		_waitResult = responseData;
		_waitDone = true;
	}
	_onResponseCb(responseData);
}

//Reports a failed request (maintenance context only)
void VEBus::notifyFailed(Data& data, RequestError error)
{
	if (data.origin != DataOrigin::Normal)
	{
		handleAssistantFailure(data, error);
		return;
	}
	if (data.responseExpected == false) return;  //e.g. SetSwitch: nobody waits for it

	ResponseData responseData;
	responseData.id = data.id;
	responseData.command = data.command;
	responseData.address = data.address;
	responseData.success = false;
	responseData.error = error;
	if (error == RequestError::ResponseError && data.responseData.size() > 6) responseData.responseCode = data.responseData[6];
	dispatchResponse(responseData);
}

void VEBus::drainFailedNotifications()
{
	std::vector<std::pair<Data, RequestError>> failed;
	{
		MutexLock lock(_semaphoreDataFifo);
		failed.swap(_failedNotifications);
	}

	for (auto& element : failed) notifyFailed(element.first, element.second);
}

void VEBus::SetLogLevel(LogLevel level)
{
	_logLevel = level;
}

VEBus::LogLevel VEBus::GetLogLevel()
{
	return _logLevel;
}

void VEBus::SetResponseCallback(std::function<void(ResponseData&)> cb)
{
	_onResponseCb = cb;
}

void VEBus::SetReceiveCallback(std::function<void(std::vector<uint8_t>&)> cb)
{
	_onReceiveCb = cb;
	_receiveCbSet = (bool)_onReceiveCb;
}

void VEBus::SetReceiveCallback(std::function<void(std::vector<uint8_t>&)> cb, Blacklist* blacklist, size_t size)
{
	if (size > 20) size = 20;
	for (size_t i = 0; i < size; i++) _blacklist[i] = blacklist[i];
	_blacklistSize = size;
	_onReceiveCb = cb;
	_receiveCbSet = (bool)_onReceiveCb;
}

void VEBus::SetReceiveCallback(std::function<void(std::vector<uint8_t>&)> cb, Whitelist* whitelist, size_t size)
{
	if (size > 20) size = 20;
	for (size_t i = 0; i < size; i++) _whitelist[i] = whitelist[i];
	_whitelistSize = size;
	_onReceiveCb = cb;
	_receiveCbSet = (bool)_onReceiveCb;
}

void VEBus::StartCommunication()
{
	_communitationIsRunning = true;
	_communitationIsResumed = true;

}

void VEBus::StopCommunication()
{
	_communitationIsRunning = false;
}

uint32_t VEBus::GetFifoSize()
{
	MutexLock lock(_semaphoreDataFifo);
	return (uint32_t)_dataFifo.size();
}

VEBus::RequestResult VEBus::WriteViaID(RamVariables variable, int16_t rawValue, bool eeprom)
{
	return queueWriteViaID(WinmonCommand::WriteRAMVar, variable, (uint16_t)rawValue, eeprom);
}

VEBus::RequestResult VEBus::WriteViaID(RamVariables variable, uint16_t rawValue, bool eeprom)
{
	return queueWriteViaID(WinmonCommand::WriteRAMVar, variable, rawValue, eeprom);
}

VEBus::RequestResult VEBus::WriteViaID(RamVariables variable, float value, bool eeprom)
{
	//no conversion info for RAM IDs outside the table -> use the raw overloads
	if (variable >= RamVariables::SizeOfRamVarStruct) return { 0, RequestError::ConvertError };
	if (!_ramVarInfoList[variable].available) return {0 , RequestError::ConvertError };
	//a single bit inside a RAM word cannot be written as a value
	if (_ramVarInfoList[variable].Offset == INT16_MIN) return { 0, RequestError::ConvertError };

	if (_ramVarInfoList[variable].Scale < 0) return WriteViaID(variable, convertRamVarToRawValueSigned(variable, value), eeprom);
	return WriteViaID(variable, convertRamVarToRawValue(variable, value), eeprom);
}

VEBus::RequestResult VEBus::WriteViaID(Settings setting, int16_t rawValue, bool eeprom)
{
	return queueWriteViaID(WinmonCommand::WriteSetting, setting, (uint16_t)rawValue, eeprom);
}

VEBus::RequestResult VEBus::WriteViaID(Settings setting, uint16_t rawValue, bool eeprom)
{
	return queueWriteViaID(WinmonCommand::WriteSetting, setting, rawValue, eeprom);
}

VEBus::RequestResult VEBus::WriteViaID(Settings setting, float value, bool eeprom)
{
	if (setting >= Settings::SizeOfSettingsStruct) return { 0, RequestError::ConvertError };
	//check against the setting info list (settings and RAM variables have
	//independent scale/type tables)
	if (_settingInfoList[setting].dataType != ResponseDataType::floatingPoint) return { 0, RequestError::ConvertError };
	uint16_t rawValue = convertSettingToRawValue(setting, value);
	if (_settingInfoList[setting].Maximum < rawValue) return {0, RequestError::OutsideUpperRange};
	if (_settingInfoList[setting].Minimum > rawValue) return {0, RequestError::OutsideLowerRange};
	return WriteViaID(setting, rawValue, eeprom);
}

VEBus::RequestResult VEBus::Write(Settings setting, uint16_t value)
{
	Data data;
	if (!getNextFreeId_1(data.id)) return { 0, RequestError::FifoFull };
	data.responseExpected = false;
	data.command = WinmonCommand::WriteSetting;
	data.address = setting;
	prepareCommandWriteAddress(data.requestData, data.id, data.command, setting);
	addOrUpdateFifo(Data(data), false);

	data.responseExpected = true;
	data.command = WinmonCommand::WriteData;
	data.address = setting;
	data.expectedResponseCode = 0x88;
	prepareCommandWriteData(data.requestData, data.id, value);
	return queueRequest(data, false);
}

VEBus::RequestResult VEBus::Write(RamVariables variable, uint16_t value)
{
	Data data;
	if (!getNextFreeId_1(data.id)) return { 0, RequestError::FifoFull };
	data.responseExpected = false;
	data.command = WinmonCommand::WriteRAMVar;
	data.address = variable;
	prepareCommandWriteAddress(data.requestData, data.id, data.command, variable);
	addOrUpdateFifo(Data(data));

	data.responseExpected = true;
	data.command = WinmonCommand::WriteData;
	data.expectedResponseCode = 0x87;
	data.address = variable;
	prepareCommandWriteData(data.requestData, data.id, value);
	return queueRequest(data);
}

VEBus::RequestResult VEBus::Read(RamVariables variable)
{
	return Read(&variable, 1);
}

//* variable size up to 6
VEBus::RequestResult VEBus::Read(RamVariables* variable, uint8_t size)
{
	if ((variable == nullptr) || (size == 0)) return { 0, RequestError::ConvertError };
	if (size > MaxReadRamVariables) return { 0, RequestError::OutsideUpperRange };
	Data data;
	if (!prepareRequest(data, WinmonCommand::ReadRAMVar, variable[0], 0x85)) return { 0, RequestError::FifoFull };
	for (uint8_t i = 0; i < size; i++) data.addresses[i] = variable[i];
	data.addressCount = size;
	prepareCommandReadMultiRAMVar(data.requestData, data.id, data.addresses, size);
	return queueRequest(data);
}

// Command: 0x31 < Lo(Setting ID) > <Hi(Setting ID)> 
// Response : 0x86 / 91 < Lo(Value) > <Hi(Value)>  
// <Value> is an unsigned 16 - bit quantity.  
// 0x86 = SettingReadOK. 
// 0x91 = Setting not supported(in which case <Value> is not valid).
VEBus::RequestResult VEBus::Read(Settings setting)
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::ReadSetting, setting, 0x86)) return { 0, RequestError::FifoFull };
	prepareCommandReadSetting(data.requestData, data.id, setting);
	return queueRequest(data);
}

VEBus::RequestResult VEBus::ReadInfo(RamVariables variable)
{
	return ReadRAMVarInfo((uint8_t)variable);
}

VEBus::RequestResult VEBus::ReadRAMVarInfo(uint8_t address)
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::GetRAMVarInfo, address, 0x8E)) return { 0, RequestError::FifoFull };
	prepareCommandReadInfo(data.requestData, data.id, data.command, address);
	return queueRequest(data);
}

VEBus::RequestResult VEBus::ReadInfo(Settings setting)
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::GetSettingInfo, setting, 0x89)) return { 0, RequestError::FifoFull };
	prepareCommandReadInfo(data.requestData, data.id, data.command, setting);
	return queueRequest(data);
}

void VEBus::SetSwitch(SwitchState state)
{
	Data data;
	data.responseExpected = false;
	//Defined values: addOrUpdateFifo() compares command and address.
	//0x3F is the switch frame type (not a winmon command), so a newer switch
	//state replaces an older one that is not yet sent.
	data.command = 0x3F;
	data.address = 0;
	prepareCommandSetSwitchState(data.requestData, state);
	addOrUpdateFifo(std::move(data));
}

VEBus::RequestResult VEBus::SetInputCurrentLimit(float amps)
{
	if (_listenOnly) return { 0, RequestError::ListenOnly };
	if (!(amps >= 0.0f)) return { 0, RequestError::OutsideLowerRange };   //also NaN
	if (amps > 6553.5f) return { 0, RequestError::OutsideUpperRange };
	Data data;
	data.responseExpected = false;
	//addOrUpdateFifo() compares command and address: address 1 keeps a pending
	//limit apart from a pending SetSwitch (address 0); a newer limit replaces an older one
	data.command = 0x3F;
	data.address = 1;
	prepareCommandSetInputCurrentLimit(data.requestData, (uint16_t)lroundf(amps * 10.0f));
	addOrUpdateFifo(std::move(data));
	return { 0, RequestError::Success };
}

VEBus::RequestResult VEBus::queueBroadcast(uint8_t command, uint8_t address, const std::vector<uint8_t>& frame)
{
	if (_listenOnly) return { 0, RequestError::ListenOnly };
	Data data;
	data.responseExpected = false;
	data.command = command;
	data.address = address;
	data.requestData = frame;
	addOrUpdateFifo(std::move(data));
	return { 0, RequestError::Success };
}

VEBus::RequestResult VEBus::SendBatteryVoltage(float volts)
{
	if (!(volts >= 0.0f)) return { 0, RequestError::OutsideLowerRange };
	if (volts > 655.35f) return { 0, RequestError::OutsideUpperRange };
	std::vector<uint8_t> frame;
	prepareCommandBatteryVoltage(frame, (uint16_t)lroundf(volts * 100.0f));
	return queueBroadcast(0x3D, 0x10, frame);
}

VEBus::RequestResult VEBus::SendDvccLimits(float chargeVoltage, float chargeCurrent, float dischargeVoltage, float dischargeCurrent)
{
	if (!(chargeVoltage >= 0.0f) || !(chargeCurrent >= 0.0f) || !(dischargeVoltage >= 0.0f) || !(dischargeCurrent >= 0.0f))
		return { 0, RequestError::OutsideLowerRange };
	if (chargeVoltage > 655.35f || dischargeVoltage > 655.35f || chargeCurrent > 1677721.5f || dischargeCurrent > 1677721.5f)
		return { 0, RequestError::OutsideUpperRange };
	std::vector<uint8_t> frame;
	prepareCommandDvccLimits(frame, (uint16_t)lroundf(chargeVoltage * 100.0f), (uint32_t)lroundf(chargeCurrent * 10.0f),
		(uint16_t)lroundf(dischargeVoltage * 100.0f), (uint32_t)lroundf(dischargeCurrent * 10.0f));
	return queueBroadcast(0x3D, 0x0F, frame);
}

VEBus::RequestResult VEBus::RequestDcInfo()
{
	std::vector<uint8_t> frame;
	prepareCommandInfoRequest(frame, 0xFF);
	return queueBroadcast(0x21, 0xFF, frame);
}

VEBus::RequestResult VEBus::RequestAcInfo()
{
	std::vector<uint8_t> frame;
	prepareCommandInfoRequest(frame, 0x00);
	return queueBroadcast(0x21, 0x00, frame);
}

uint32_t VEBus::GetLastForeignMasterMs()
{
	return _lastForeignMasterMs;
}

bool VEBus::IsForeignMasterActive(uint32_t maxAgeMs)
{
	//Read before vebusMillis(): the communication task may update it in between
	uint32_t last = _lastForeignMasterMs;
	return (last != 0) && ((vebusMillis() - last) < maxAgeMs);
}

VEBus::RequestResult VEBus::SendStateOfCharge(float percent)
{
	if (!(percent >= 0.0f)) return { 0, RequestError::OutsideLowerRange };
	if (percent > 100.0f) return { 0, RequestError::OutsideUpperRange };
	std::vector<uint8_t> frame;
	prepareCommandStateOfCharge(frame, (uint16_t)lroundf(percent * 2.0f));
	return queueBroadcast(0x38, 0x04, frame);
}

void VEBus::SetPanelDetectPin(int8_t pin, bool activeHigh)
{
	setupControlLine(_panelDetect, pin, activeHigh);
}

void VEBus::SetStandbyPin(int8_t pin, bool activeHigh)
{
	setupControlLine(_standby, pin, activeHigh);
}

void VEBus::SetPanelDetect(bool active)
{
	writeControlLine(_panelDetect, active);
}

void VEBus::SetStandby(bool active)
{
	writeControlLine(_standby, active);
}

bool VEBus::GetPanelDetect()
{
	return _panelDetect.active;
}

bool VEBus::GetStandby()
{
	return _standby.active;
}

void VEBus::setupControlLine(ControlLine& line, int8_t pin, bool activeHigh)
{
	line.pin = pin;
	line.activeHigh = activeHigh;
	if (pin < 0) return;
	//Set the inactive level before switching to output, so the line is never pulled by accident
	vebusPinOutput(pin, !activeHigh);
	writeControlLine(line, false);
}

void VEBus::writeControlLine(ControlLine& line, bool active)
{
	//Listen-only: a control line is never pulled (releasing it is allowed)
	if (_listenOnly && active) return;
	line.active = active;
	if (line.pin < 0) return;
	bool level = line.activeHigh ? active : !active;
	vebusPinWrite(line.pin, level);
}

RAMVarInfo VEBus::GetRamVarInfo(RamVariables variable)
{
	return GetRamVarInfo((uint8_t)variable);   //bounds checked
}

RAMVarInfo VEBus::GetRamVarInfo(uint8_t address)
{
	if (address >= RamVariables::SizeOfRamVarStruct) return RAMVarInfo{};
	return _ramVarInfoList[address];
}

SettingInfo VEBus::GetSettingInfo(Settings setting)
{
	if (setting >= Settings::SizeOfSettingsStruct) return SettingInfo{};
	return _settingInfoList[setting];
}

bool VEBus::NewMasterMultiLedAvailable()
{
	return _masterMultiLedNewData;
}

MasterMultiLed VEBus::GetMasterMultiLed()
{
	MutexLock lock(_semaphoreStatus);
	_masterMultiLedNewData = false;
	return _masterMultiLed;
}

bool VEBus::NewMultiPlusStatusAvailable()
{
	return _multiPlusStatusNewData;
}

MultiPlusStatus VEBus::GetMultiPlusStatus()
{
	MutexLock lock(_semaphoreStatus);
	_multiPlusStatusNewData = false;
	return _multiPlusStatus;
}

bool VEBus::NewDcInfoAvailable()
{
	return _dcInfo.newInfo;
}

DcInfo VEBus::GetDcInfo()
{
	MutexLock lock(_semaphoreStatus);
	_dcInfo.newInfo = false;
	return _dcInfo;
}

AcInfo VEBus::GetAcInfo(uint8_t type)
{
	MutexLock lock(_semaphoreStatus);
	for (auto& element : _acInfo) {
		if (element.Phase != type) continue;
		element.newInfo = false;
		return element;
	}
	return AcInfo{};
}

uint8_t VEBus::NewAcInfoAvailable()
{
	//must lock: the communication task may push_back new phases concurrently
	MutexLock lock(_semaphoreStatus);
	for (const auto& element : _acInfo) {
		if (element.newInfo) return element.Phase;
	}
	return 0;
}

VEBus::RequestResult VEBus::ReadSoftwareVersion()
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::SendSoftwareVersionPart0, 0, 0x82)) return { 0, RequestError::FifoFull };
	prepareCommandReadSoftwareVersion(data.requestData, data.id, data.command);
	return queueRequest(data);
}

VEBus::RequestResult VEBus::ReadSerialNumber()
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::SendSerialNumber, 0, 0x9D)) return { 0, RequestError::FifoFull };
	prepareCommandReadSoftwareVersion(data.requestData, data.id, data.command); //same layout: no argument
	return queueRequest(data);
}

size_t VEBus::GetSerialNumber(char* buffer, size_t size)
{
	if ((buffer == nullptr) || (size == 0)) return 0;
	MutexLock lock(_semaphoreStatus);
	size_t len = strnlen(_serialNumber, SerialNumberMax);
	if (len >= size) len = size - 1;
	memcpy(buffer, _serialNumber, len);
	buffer[len] = 0;
	return len;
}

//Answer to Winmon 0x3B, ours or another master's: 83 83 FE <nr> 00 <id> 9D <ASCII> <cs> FF
void VEBus::decodeSerialNumber(std::vector<uint8_t>& buffer)
{
	if (buffer.size() < 10) return;
	char serial[SerialNumberMax] = {};
	size_t len = 0;
	for (size_t i = 7; (i + 2 < buffer.size()) && (len < SerialNumberMax - 1); i++)
	{
		if ((buffer[i] < 0x20) || (buffer[i] > 0x7E)) return; //not text: ignore the frame
		serial[len++] = (char)buffer[i];
	}
	if (len == 0) return;
	MutexLock lock(_semaphoreStatus);
	memcpy(_serialNumber, serial, SerialNumberMax);
}

VEBus::RequestResult VEBus::ReadDeviceState()
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::GetSetDeviceState, 0, 0x94)) return { 0, RequestError::FifoFull };
	prepareCommandSetGetDeviceState(data.requestData, data.id, CommandDeviceState::Inquire);
	return queueRequest(data);
}

VEBus::RequestResult VEBus::ForceDeviceState(CommandDeviceState command, bool allowEqualise)
{
	if (command > CommandDeviceState::ForceToFloat) return { 0, RequestError::OutsideUpperRange };
	if (command == CommandDeviceState::ForceToEqualise && !allowEqualise) return { 0, RequestError::OutsideUpperRange };
	Data data;
	//the address is not on the wire: it keeps a status poll (address 0) from replacing the command
	if (!prepareRequest(data, WinmonCommand::GetSetDeviceState, (uint8_t)command, 0x94)) return { 0, RequestError::FifoFull };
	prepareCommandSetGetDeviceState(data.requestData, data.id, command);
	return queueRequest(data, false);
}

//Only a request that is not sent yet can be replaced, a sent one still gets its answer
bool VEBus::replaces(const Data& data, const Data& pending)
{
	if (pending.IsSent || pending.address != data.address || pending.command != data.command) return false;
	//a normal request never replaces an internal one (assistant scan, header check, ...)
	if (pending.origin != data.origin) return false;
	//a multi read is only replaced by a read of the same variables
	return pending.addressCount == data.addressCount
		&& memcmp(pending.addresses, data.addresses, data.addressCount) == 0;
}

void VEBus::addOrUpdateFifo(Data&& data, bool updateIfExist)
{
	data.responseData.clear();
	data.sentTimeMs = vebusMillis();

	MutexLock lock(_semaphoreDataFifo);
	//Single entry point into the send FIFO: nothing is queued in listen-only mode. A request
	//that was accepted before the mode was switched on still gets its callback.
	if (_listenOnly)
	{
		if (data.responseExpected) _failedNotifications.push_back(std::make_pair(std::move(data), RequestError::ListenOnly));
		return;
	}
	if (data.origin != DataOrigin::Normal && _assistantReset)
	{
		_failedNotifications.push_back(std::make_pair(std::move(data), RequestError::AssistantChanged));
		return;
	}
	if (updateIfExist)
	{
		for (auto& element : _dataFifo) {

			if (replaces(data, element))
			{
				//every queued request gets one callback (reported by Maintain())
				if (element.id != data.id) _failedNotifications.push_back(std::make_pair(std::move(element), RequestError::Superseded));
				element = std::move(data);
				return;
			}
		}
	}

	_dataFifo.push_back(std::move(data));
}

//possible ID_1 between 0x80 and 0xFF (0xE4-0xE7 used from Venus OS)
//* return false if no ID free
bool VEBus::getNextFreeId_1(uint8_t& id)
{
	AssistantLock assistantLock(_semaphoreAssistant);
	MutexLock lock(_semaphoreDataFifo);
	for (uint8_t i = 0; i < 127; i++)
	{
		//Must be reset for every candidate, otherwise one used ID blocks all others
		bool idUsed = false;
		++_id;
		if (_id < 0x80) _id = 0x80;
		//skip the IDs a Venus OS / GX device (E4..E7) and an MK3 (E8..EB) use on the same bus
		if (_id >= 0xE4 && _id <= 0xEB) _id = 0xEC;

		for (auto& element : _dataFifo) {

			if (element.id == _id)
			{
				idUsed = true;
				break;
			}
		}

		//IDs reserved by waiting assistant requests
		for (auto& element : _assistantPending) {

			if (element.id == _id)
			{
				idUsed = true;
				break;
			}
		}

		if (!idUsed)
		{
			id = _id;
			return true;
		}
	}
	return false;
}

void VEBus::DestuffingFAtoFF(std::vector<uint8_t>& buffer)
{
	VEBusMessageBuilder::destuffingFAtoFF(buffer);
}

uint32_t VEBus::GetChecksumErrorCount()
{
	return _checksumErrorCount;
}

//Runs on core VEBUS_TASK_CORE
ReceivedMessageType VEBus::decodeVEbusFrame(std::vector<uint8_t>& buffer)
{
	ReceivedMessageType result = ReceivedMessageType::Unknown;
	//Address (2) + frame type + frame number + first data byte are accessed below
	if (buffer.size() < 5) return ReceivedMessageType::Unknown;
	if ((buffer[0] != MP_ID_0) || (buffer[1] != MP_ID_1)) return ReceivedMessageType::Unknown;
	if ((buffer[2] == SYNC_FRAME) && (buffer.size() == 10) && (buffer[4] == SYNC_BYTE)) return ReceivedMessageType::sync;
	if (buffer[2] != DATA_FRAME) return ReceivedMessageType::Unknown;

	switch (buffer[4]) {
	case 0x00:
	{
		if (buffer.size() < 6) return ReceivedMessageType::Unknown;
		if ((buffer.size() > 6) && (buffer[6] == 0x9D)) decodeSerialNumber(buffer);
		if (_openRequest == OpenRequest::Winmon && buffer[5] == _openRequestId) _openRequest = OpenRequest::None;
		observeAnswer(buffer);
		MutexLock lock(_semaphoreDataFifo);
		for (uint8_t i = 0; i < _dataFifo.size(); i++)
		{
			if (_dataFifo[i].id != buffer[5]) continue;
			_dataFifo[i].responseData = buffer;
			break;
		}
		break;
	}
	case 0x20: //Info Frame
		if (_openRequest == OpenRequest::Info) _openRequest = OpenRequest::None;
	{
		if (buffer.size() < 20) return ReceivedMessageType::Unknown;
		decodeInfoFrame(buffer);
		break;
	}
	case 0x38:
	{
		//Start frame 38 01 C0 C0: seen at every start of a Multiplus-II, also when the
		//front switch moves from I to II (RAM settings lost without a sync loss)
		if ((buffer.size() >= 10) && (buffer[5] == 0x01) && (buffer[6] == 0xC0) && (buffer[7] == 0xC0))
		{
			onDeviceRestart();
			result = ReceivedMessageType::Known;
		}
		break;
	}
	case 0x41:
	{
		if ((buffer.size() == 19) && (buffer[5] == 0x10))
		{
			decodeMasterMultiLed(buffer);
			result = ReceivedMessageType::Known;
		}
		break;
	}
	case 0x70:
	{
		if (isBatteryConditionFrame(buffer))
		{
			decodeBatteryCondition(buffer);
			result = ReceivedMessageType::Known;
		}
		break;
	}
	case 0x80:
	{
		decodeChargerInverterCondition(buffer);
		result = ReceivedMessageType::Known;
		break;
	}
	case 0xE4:
	{
		if (buffer.size() == 21)
		{
			result = ReceivedMessageType::AcPhaseInformation;
			//byte 6/7: period in 0.4 us ticks
			_acPeriod = (uint16_t)(((uint16_t)buffer[7] << 8) | buffer[6]);
			_acPeriodMs = seenNow();
		}
		break;
	}
	}

	return result;
}

void VEBus::decodeChargerInverterCondition(std::vector<uint8_t>& buffer)
{
	//Byte 6 differs between devices (0x12/0x13 Multiplus-II 12/3000, 0x14 seen on another
	//Multiplus-II): only its high nibble is checked, bit 0 = DC level allows inverting.
	//Byte 12 is not checked: usually 0x00, but 0x02 seen while the device was switched off (meaning unknown).
	if ((buffer.size() == 19) && (buffer[5] == 0x80) && ((buffer[6] & 0xF0) == 0x10) && (buffer[8] == 0x80) && ((buffer[11] & 0x10) == 0x10))
	{
		if (_masterMultiLed.BatteryFlags != buffer[7])
		{
			MutexLock lock(_semaphoreStatus);
			_masterMultiLed.BatteryFlags = buffer[7];
			_masterMultiLed.LowBattery = (buffer[7] & LOW_BATTERY) != 0;
			//without a LED frame the other fields (LEDs, switch register) are not known yet
			if (_masterMultiLedReceived)
			{
				_masterMultiLedNewData = true;
				_masterMultiLedLogged = false;
			}
		}

		bool dcLevelAllowsInverting = (buffer[6] & 0x01);
		float dcCurrentA = (int16_t)(((uint16_t)buffer[10] << 8) | buffer[9]) / 10.0f; //signed like RAM variable IBat, negative = discharging
		float temp = 0;
		bool hasTemp = (buffer[11] & 0xF0) == 0x30;
		if (hasTemp) temp = buffer[15] / 10.0f;

		bool newValue = !_chargerConditionReceived || (hasTemp && !_multiPlusStatus.TempValid);
		newValue |= _multiPlusStatus.DcLevelAllowsInverting != dcLevelAllowsInverting;
		newValue |= _multiPlusStatus.DcCurrentA != dcCurrentA;
		if (hasTemp) newValue |= _multiPlusStatus.Temp != temp;

		if (newValue)
		{
			MutexLock lock(_semaphoreStatus);
			_multiPlusStatus.DcLevelAllowsInverting = dcLevelAllowsInverting;
			_multiPlusStatus.DcCurrentA = dcCurrentA;
			_chargerConditionReceived = true;
			_multiPlusStatus.ConditionValid = true;
			_multiPlusStatusNewData = true;
			_multiPlusStatusLogged = false;
			if (hasTemp)
			{
				_multiPlusStatus.Temp = temp;
				_multiPlusStatus.TempValid = true;
			}
		}
	}
}

//Battery condition 0x70: 83 83 FE nr 70 <8x|9x> <CVL lo hi> <CCL lo hi> <SoC lo hi> 00 cs FF
//Echo of the DVCC values a GX device sends (GX frames 0x3D/0x38): charge voltage limit
//(0.01 V), charge current limit (0.1 A), state of charge (0.5 %). Verified with a
//capture while charging. Only the structure of byte 5 is checked:
//seen are 0x81..0x82 and 0x91..0x93, while charging the low nibble is the charge phase
//(1 bulk, 2 absorption, 3 float).
bool VEBus::isBatteryConditionFrame(const std::vector<uint8_t>& buffer)
{
	return (buffer.size() == 15) && ((buffer[5] & 0xE0) == 0x80) && (buffer[12] == 0x00);
}

//The caller checked the frame with isBatteryConditionFrame()
void VEBus::decodeBatteryCondition(std::vector<uint8_t>& buffer)
{
	float cvl = (((uint16_t)buffer[7] << 8) | buffer[6]) / 100.0f;
	float ccl = (((uint16_t)buffer[9] << 8) | buffer[8]) / 10.0f;
	float soc = (((uint16_t)buffer[11] << 8) | buffer[10]) / 2.0f;
	if (!_batteryConditionReceived || (cvl != _multiPlusStatus.ChargeVoltageLimitV) ||
		(ccl != _multiPlusStatus.ChargeCurrentLimitA) || (soc != _multiPlusStatus.StateOfChargePct))
	{
		MutexLock lock(_semaphoreStatus);
		_batteryConditionReceived = true;
		_multiPlusStatus.BatteryConditionValid = true;
		_multiPlusStatus.ChargeVoltageLimitV = cvl;
		_multiPlusStatus.ChargeCurrentLimitA = ccl;
		_multiPlusStatus.StateOfChargePct = soc;
		_multiPlusStatusNewData = true;
		_multiPlusStatusLogged = false;
	}
}

void VEBus::decodeMasterMultiLed(std::vector<uint8_t>& buffer)
{
	LEDData lEDon{};
	LEDData lEDblink{};
	lEDon.value = buffer[6];
	lEDblink.value = buffer[7];
	uint8_t batteryFlags = buffer[8];
	uint8_t lED_AcInputConfiguration = buffer[9];
	float minimumInputCurrentLimit = (((uint16_t)buffer[11] << 8) | buffer[10]) / 10.0f;
	float maximumInputCurrentLimit = (((uint16_t)buffer[13] << 8) | buffer[12]) / 10.0f;
	float actualInputCurrentLimit = (((uint16_t)buffer[15] << 8) | buffer[14]) / 10.0f;
	uint8_t switchRegister = buffer[16];

	//LED test of a restarting device: the same LEDs are "on" and "blink"
	bool ledTest = (lEDon.value == 0x0E) && (lEDblink.value == 0x0E);
	if (ledTest && !_ledTestSeen) onDeviceRestart();
	_ledTestSeen = ledTest;

	bool newValue = !_masterMultiLedReceived;

	newValue |= _masterMultiLed.LEDon.value != lEDon.value;
	newValue |= _masterMultiLed.LEDblink.value != lEDblink.value;
	newValue |= _masterMultiLed.BatteryFlags != batteryFlags;
	newValue |= _masterMultiLed.AcInputConfiguration != lED_AcInputConfiguration;
	newValue |= _masterMultiLed.MinimumInputCurrentLimitA != minimumInputCurrentLimit;
	newValue |= _masterMultiLed.MaximumInputCurrentLimitA != maximumInputCurrentLimit;
	newValue |= _masterMultiLed.ActualInputCurrentLimitA != actualInputCurrentLimit;
	newValue |= _masterMultiLed.SwitchRegister != switchRegister;

	if (newValue)
	{
		MutexLock lock(_semaphoreStatus);
		_masterMultiLed.LEDon.value = lEDon.value;
		_masterMultiLed.LEDblink.value = lEDblink.value;
		_masterMultiLed.BatteryFlags = batteryFlags;
		_masterMultiLed.LowBattery = (batteryFlags & LOW_BATTERY) != 0;
		_masterMultiLed.AcInputConfiguration = lED_AcInputConfiguration;
		_masterMultiLed.MinimumInputCurrentLimitA = minimumInputCurrentLimit;
		_masterMultiLed.MaximumInputCurrentLimitA = maximumInputCurrentLimit;
		_masterMultiLed.ActualInputCurrentLimitA = actualInputCurrentLimit;
		_masterMultiLed.SwitchRegister = switchRegister;
		_masterMultiLedReceived = true;
		_masterMultiLedNewData = true;
		_masterMultiLedLogged = false;
	}
}

void VEBus::decodeInfoFrame(std::vector<uint8_t>& buffer)
{
	switch (buffer[9])
	{
	case VEBusDefinition::L4:
	case VEBusDefinition::L3:
	case VEBusDefinition::L2:
	case VEBusDefinition::S_L1: // 83 83 FE 1B 20 01 01 00 04 08 00 00 00 00 C6 59 1E 00 00 7D FF 
	case VEBusDefinition::S_L2:
	case VEBusDefinition::S_L3:
	case VEBusDefinition::S_L4:
	{
		AcInfo info{};
		info.Phase = (PhaseInfo)buffer[9];
		info.State = (PhaseState)buffer[8];
		info.MainVoltage = convertRamVarToValueSigned(RamVariables::UBat, (buffer[11] << 8 | buffer[10]));
		info.MainCurrent = convertRamVarToValueSigned(RamVariables::IInverterRMS, (buffer[13] << 8 | buffer[12])) * buffer[5]; // buffer[5] -> BF factor
		info.InverterVoltage = convertRamVarToValueSigned(RamVariables::UBat, (buffer[15] << 8 | buffer[14]));
		info.InverterCurrent = convertRamVarToValueSigned(RamVariables::IInverterRMS, (buffer[17] << 8 | buffer[16])) * buffer[6]; // buffer[6] -> Inverter factor
		//info.MainFrequency = convertSettingToValue(Settings::RepeatedAbsorptionTime,buffer[18]);

		MutexLock lock(_semaphoreStatus);
		bool phaseInfoFound = false;
		for (auto& element : _acInfo) {
			if (info.Phase != element.Phase) continue;
			phaseInfoFound = true;
			const uint16_t phaseBit = (uint16_t)(1u << info.Phase);
			if ((info == element) && !(_acInfoReport & phaseBit)) return;
			_acInfoReport &= (uint16_t)~phaseBit;
			element = info;
			element.newInfo = true;
			break;
		}

		if (phaseInfoFound == false)
		{
			info.newInfo = true;
			_acInfo.push_back(info);
		}
		break;
	}
	case VEBusDefinition::DC: // 83 83 FE 72 20 40 A5 C4 01 0C 33 05 12 00 00 00 00 00 86 EB FF
	{
		DcInfo info{};
		info.Voltage = convertRamVarToValueSigned(RamVariables::UBat, (buffer[11] << 8 | buffer[10]));
		info.CurrentInverting = convertRamVarToValueSigned(RamVariables::IBat, (buffer[12] | (buffer[13] << 8) | (buffer[14] << 16)));
		info.CurrentCharging = convertRamVarToValueSigned(RamVariables::IBat, (buffer[15] | (buffer[16] << 8) | (buffer[17] << 16)));
		//info.InverterFrequency = 1 / convertSettingToValue(Settings::RepeatedAbsorptionTime, buffer[18]) * 10;

		if (_dcInfoReceived && (info == _dcInfo)) break;
		info.newInfo = true;
		MutexLock lock(_semaphoreStatus);
		_dcInfoReceived = true;
		_dcInfo = info;
		break;
	}
	default:
		break;
	}
}

//Runs on core VEBUS_TASK_CORE
void VEBus::commandHandling()
{
	if (!_communitationIsRunning) return;

	if (_communitationIsResumed.exchange(false))
	{
		_serial.flushInput();
	}

	int nr = _serial.available();
	if (nr == 0) return;
	if (nr > (int)sizeof(_rxChunk)) nr = sizeof(_rxChunk);

	nr = _serial.read(_rxChunk, nr);
	for (int n = 0; n < nr; n++)
	{
		_receiveBuffer.push_back(_rxChunk[n]);
		if (_receiveBuffer.back() != END_OF_FRAME)
		{
			//No End Of Frame received (noise) -> do not grow forever
			if (_receiveBuffer.size() > 64) _receiveBuffer.clear();
			continue;
		}

		const ReceivedMessageType messageType = handleFrame(_receiveBuffer);
		//Save the frame number before the buffer is cleared
		const uint8_t frameNr = (_receiveBuffer.size() > 3) ? _receiveBuffer[3] : 0;
		_receiveBuffer.clear();

		//More bytes after the sync frame: the time to answer it is over
		if (messageType == ReceivedMessageType::sync) handleSync(frameNr, n == nr - 1);
	}
}

//Complete frame as received (stuffed, with checksum), destuffed afterwards.
//Unknown if the checksum is wrong.
//Runs on core VEBUS_TASK_CORE
ReceivedMessageType VEBus::handleFrame(std::vector<uint8_t>& frame)
{
	storeReceivedFrame(frame);

	//Checksum is calculated over the stuffed frame -> check before destuffing
	if (!checksumIsValid(frame))
	{
		_checksumErrorCount++;
		return ReceivedMessageType::Unknown;
	}

	destuffingFAtoFF(frame);
	//Assistant upload (commands 0x58..0x5F, e.g. from VEConfigure): the list is no longer valid
	if ((frame.size() > 8) && (frame[1] == MK3_ID_1) && (frame[2] == DATA_FRAME)
		&& (frame[4] == 0x00) && ((frame[6] & 0xF8) == 0x58))
	{
		onDeviceRestart();
	}
	//another master (GX device: 8F F7): neither the device nor our own echo (98 F7)
	if ((frame.size() > 4) && (frame[1] == MK3_ID_1) && (frame[0] != MK3_ID_0))
	{
		_lastForeignMasterMs = seenNow();
		observeOpenRequest(frame);
		observeRequest(frame);
	}
	return decodeVEbusFrame(frame);
}

//Entry of the blacklist or whitelist: byte value at a position of the frame
template <typename Filter>
static bool matchesAny(const Filter* filters, size_t count, const std::vector<uint8_t>& frame)
{
	for (size_t i = 0; i < count; i++)
	{
		if ((filters[i].at < frame.size()) && (filters[i].value == frame[filters[i].at])) return true;
	}
	return false;
}

//Keeps the frame for the receive callback (called by Maintain())
//Runs on core VEBUS_TASK_CORE
void VEBus::storeReceivedFrame(const std::vector<uint8_t>& frame)
{
	if (!_receiveCbSet) return;
	if ((_whitelistSize > 0) && !matchesAny(_whitelist, _whitelistSize, frame)) return;
	if (matchesAny(_blacklist, _blacklistSize, frame)) return;

	MutexLock lock(_semaphoreReceiveData);
	if (_receiveBufferList.size() < ReceiveListMax) _receiveBufferList.push_back(frame);
	else _receiveDroppedCount++;
}

//The device sent a sync frame: now one request can be sent, if it is still in time
//Runs on core VEBUS_TASK_CORE
void VEBus::handleSync(uint8_t frameNr, bool inTime)
{
	_lastSyncMs = vebusMillis();
	{
		//The FIFO is only read under the lock: request functions may
		//push_back (and reallocate) concurrently from other tasks.
		MutexLock lock(_semaphoreDataFifo);
		//Listen-only: never answer a sync frame (FIFO entries time out)
		//Paused (SetTransmitEnabled()): the entries stay queued
		if (_listenOnly || !_transmitEnabled || _dataFifo.empty()) return;
		if (inTime)
		{
			sendNextRequest(frameNr);
			return;
		}
	}
	//Not the best idea to log in the communication task, at least not with the lock
	if (_logLevel >= LogLevel::Warning) _log.println("too late");
}

//Runs on core VEBUS_TASK_CORE, call it with the FIFO lock.
void VEBus::sendNextRequest(uint8_t frameNr)
{
	//One request at a time: the device drops answers if a second request
	//arrives before it answered the first one, also one of another master
	if (answerPending()) return;

	auto next = std::find_if(_dataFifo.begin(), _dataFifo.end(), [](const Data& element) { return !element.IsSent; });
	if (next == _dataFifo.end()) return;

	if (sendData(*next, frameNr))
	{
		if (next->command == 0x21) setOpenRequest(OpenRequest::Info);
		if (!next->responseExpected) _dataFifo.erase(next);
	}
	//Give up after repeated collisions (reported by Maintain())
	else if (next->resendCount > MAX_RESEND)
	{
		_failedNotifications.push_back(std::make_pair(std::move(*next), RequestError::Collision));
		_dataFifo.erase(next);
	}
}

//Runs on core VEBUS_TASK_CORE
void VEBus::setOpenRequest(OpenRequest type, uint8_t id)
{
	_openRequest = type;
	_openRequestId = id;
	_openRequestMs = vebusMillis();
}

//Frame of another master (destuffed): does the device owe an answer to it?
//Runs on core VEBUS_TASK_CORE
void VEBus::observeOpenRequest(const std::vector<uint8_t>& buffer)
{
	if (buffer[2] != DATA_FRAME) return;
	//Winmon request: xx F7 FE nr 00 id cmd ..., answered with the same id
	if ((buffer.size() > 8) && (buffer[4] == 0x00)) setOpenRequest(OpenRequest::Winmon, buffer[5]);
	//xx F7 FE nr 21 00 00 00 00 <sub> ...: 08 = info request, answered with a frame 0x20
	else if ((buffer.size() > 11) && (buffer[4] == 0x21))
	{
		if (buffer[9] == 0x08) setOpenRequest(OpenRequest::Info);
		else if (buffer[9] == 0x0E) setOpenRequest(OpenRequest::Snapshot);
	}
}

//Runs on core VEBUS_TASK_CORE, call it with the FIFO lock.
//True while the device still owes an answer to us or to another master. A lost
//answer blocks the bus only for ANSWER_WAIT_MS (the request itself is repeated
//after RESPONSE_TIMEOUT).
bool VEBus::answerPending()
{
	uint32_t now = vebusMillis();
	if (_openRequest != OpenRequest::None)
	{
		uint32_t waitMs = (_openRequest == OpenRequest::Snapshot) ? SNAPSHOT_WAIT_MS : ANSWER_WAIT_MS;
		if ((now - _openRequestMs) <= waitMs) return true;
		_openRequest = OpenRequest::None;
	}
	for (const auto& element : _dataFifo)
	{
		if (element.IsSent && element.responseExpected && element.responseData.empty()
			&& (now - element.sentTimeMs) <= ANSWER_WAIT_MS) return true;
	}
	return false;
}

//Returns false if the bus is busy or a collision was detected (see SetCollisionDetection())
bool VEBus::sendData(VEBus::Data& data, uint8_t& frameNr)
{
	//The stored request stays without header, stuffing and checksum (it may be sent again)
	std::vector<uint8_t> frame;
	frame.reserve(32);   //header (4) + request + escaped bytes + checksum: no growing in between
	frame = data.requestData;
	prepareCommand(frame, frameNr);
	stuffingFAtoFF(frame);
	appendChecksum(frame);

	//Another master (GX) already answers this sync: its frame would be destroyed.
	//Checked as late as possible, the request stays queued for the next sync.
	if (!_serial.lineIdle()) return false;

	_serial.write(frame.data(), frame.size());

	if (_collisionDetection)
	{
		//Wait until the last bit is sent, then read the collision flag
		_serial.waitTxDone();
		if (_serial.collisionDetected())
		{
			_collisionCount++;
			data.resendCount++;
			data.IsSent = false;
			data.sentTimeMs = vebusMillis();
			return false;
		}
	}

	data.sentTimeMs = vebusMillis();
	data.IsSent = true;
	data.IsLogged = false;
	return true;
}

void VEBus::SetCollisionDetection(bool enable)
{
	_collisionDetection = enable;
}

uint32_t VEBus::GetCollisionCount()
{
	return _collisionCount;
}

void VEBus::SetListenOnly(bool enable)
{
	_listenOnly = enable;
	if (!enable) return;
	//release active control lines
	writeControlLine(_panelDetect, false);
	writeControlLine(_standby, false);
}

bool VEBus::GetListenOnly()
{
	return _listenOnly;
}

void VEBus::SetTransmitEnabled(bool enable)
{
	if (enable)
	{
		//Before the flag: nothing that waited may be sent
		if (!_transmitEnabled) dropPendingWrites();
		_transmitEnabled = true;
		return;
	}
	_transmitEnabled = false;
	//The communication task sends while it holds the FIFO lock: once we get it,
	//no new frame can start anymore.
	MutexLock lock(_semaphoreDataFifo);
	_serial.waitTxDone();
}

void VEBus::dropPendingWrites()
{
	auto keep = [](const Data& data)
	{
		switch (data.command)
		{
		case WinmonCommand::ReadRAMVar:
		case WinmonCommand::ReadSetting:
		case WinmonCommand::GetSettingInfo:
		case WinmonCommand::GetRAMVarInfo:
		case WinmonCommand::SendSoftwareVersionPart0:
		case WinmonCommand::SendSoftwareVersionPart1:
		case WinmonCommand::SendSerialNumber:
			//the read part of a bit write counts as write
			return !data.assistant.write;
		case WinmonCommand::GetSetDeviceState:
			return data.address == 0;   //Inquire
		case 0x3F:
			//Switch state / input current limit: a newer command replaces an older
			//one, so it is the latest wish and nobody would report its loss
			return true;
		default:
			return false;
		}
	};

	AssistantLock assistantLock(_semaphoreAssistant);
	//assistant writes still waiting for a scan or header check
	for (size_t i = 0; i < _assistantPending.size();)
	{
		if (!_assistantPending[i].write) { i++; continue; }
		failPendingAssistantRequest(i, RequestError::Timeout);
	}

	MutexLock lock(_semaphoreDataFifo);
	for (auto it = _dataFifo.begin(); it != _dataFifo.end();)
	{
		if (it->IsSent || keep(*it)) { ++it; continue; }
		if (it->responseExpected) _failedNotifications.push_back(std::make_pair(*it, RequestError::Timeout));
		it = _dataFifo.erase(it);
	}
}

bool VEBus::GetTransmitEnabled()
{
	return _transmitEnabled;
}

bool VEBus::IsBusActive(uint32_t maxAgeMs)
{
	uint32_t lastSync = _lastSyncMs;
	return (lastSync != 0) && ((vebusMillis() - lastSync) <= maxAgeMs);
}

uint32_t VEBus::GetReceiveDroppedCount()
{
	return _receiveDroppedCount;
}

void VEBus::checkResponseMessage()
{
	//Called on every Maintain(): no memory is allocated while there is no answer
	bool answered = false;
	{
		MutexLock lock(_semaphoreDataFifo);
		for (const auto& element : _dataFifo) if (!element.responseData.empty()) answered = true;
	}
	if (!answered) return;

	bool dataToSave = false;
	bool assistantFailed = false;
	bool failed = false;
	Data data;
	//Held until an assistant answer is processed: another task must not see the
	//moment between the read and the write part of a bit write
	AssistantLock assistantLock(_semaphoreAssistant);
	{
		MutexLock lock(_semaphoreDataFifo);
		for (uint8_t i = 0; i < _dataFifo.size();)
		{
			if (_dataFifo[i].responseData.size() == 0) {
				i++;
				continue;
			}

			if ((_dataFifo[i].responseData.size() > 6) && (_dataFifo[i].responseData[6] == _dataFifo[i].expectedResponseCode))
			{
				data = std::move(_dataFifo[i]);
				dataToSave = true;
				_dataFifo.erase(_dataFifo.begin() + i);
				break;
			}

			//Error answer to an assistant request: no resend, handled below
			if (_dataFifo[i].origin != DataOrigin::Normal)
			{
				data = std::move(_dataFifo[i]);
				assistantFailed = true;
				_dataFifo.erase(_dataFifo.begin() + i);
				break;
			}

			if (_dataFifo[i].resendCount >= MAX_RESEND) {
				data = std::move(_dataFifo[i]);
				failed = true;
				_dataFifo.erase(_dataFifo.begin() + i);
				break;
			}
			else {
				//Discard the wrong response, otherwise it is evaluated again on the next call
				_dataFifo[i].responseData.clear();
				_dataFifo[i].resendCount++;
				_dataFifo[i].IsSent = false;
				_dataFifo[i].sentTimeMs = vebusMillis();
				break;
			}
		}
	}

	//callbacks of normal requests run without the lock
	if (data.origin == DataOrigin::Normal) assistantLock.release();

	if (dataToSave) saveResponseData(data);
	if (assistantFailed) handleAssistantFailure(data, RequestError::ResponseError);
	if (failed) notifyFailed(data, RequestError::ResponseError);
}

void VEBus::convertRamValue(uint8_t address, uint8_t lo, uint8_t hi, RamValue& value)
{
	uint16_t unsignedRaw = ((uint16_t)hi << 8) | lo;
	int16_t signedRaw = (int16_t)unsignedRaw;
	value.address = address;
	//RAM ID without an entry in the conversion table (e.g. Read((RamVariables)99)):
	//no conversion possible -> raw value, unsigned and signed
	if (address >= RamVariables::SizeOfRamVarStruct)
	{
		value.dataType = ResponseDataType::signedInteger;
		value.valueUint32 = unsignedRaw;
		value.valueint32 = signedRaw;
		return;
	}
	value.dataType = _ramVarInfoList[address].dataType;
	if (!_ramVarInfoList[address].available) return;
	switch (_ramVarInfoList[address].dataType)
	{
	case VEBusDefinition::floatingPoint:
		//the converter applies scale AND offset - do not add the offset again here
		if (_ramVarInfoList[address].Scale < 0) value.valueFloat = convertRamVarToValueSigned((RamVariables)address, signedRaw);
		else value.valueFloat = convertRamVarToValue((RamVariables)address, unsignedRaw);
		break;
	case VEBusDefinition::unsignedInteger:
		value.valueUint32 = unsignedRaw;
		break;
	case VEBusDefinition::signedInteger:
		value.valueint32 = signedRaw;
		break;
	default:
		break;
	}
}

void VEBus::saveResponseData(Data& data)
{
	if (data.origin != DataOrigin::Normal)
	{
		handleAssistantResponse(data);
		return;
	}

	bool callResponseCb = false;
	ResponseData responseData;
	responseData.id = data.id;
	responseData.command = data.command;
	responseData.address = data.address;

	switch (data.command)
	{
	case VEBusDefinition::SendSoftwareVersionPart0:
	{
		if (data.responseData.size() != 19) {
			if (_logLevel >= LogLevel::Warning) _log.printf("SendSoftwareVersionPart0 wrong size %d\n", data.responseData.size());
			break;
		}
		callResponseCb = true;
		responseData.valueUint32 = (data.responseData[7]) | (data.responseData[8] << 8) | (data.responseData[9] << 16) | (data.responseData[10] << 24);
		responseData.dataType = ResponseDataType::unsignedInteger;
		//[11] [12] [13] [14] [15] [16] still unknown
		// 08   1D 	 00   00   39   10
		break;
	}
	case VEBusDefinition::SendSoftwareVersionPart1:
		break;
	case VEBusDefinition::SendSerialNumber:
		callResponseCb = true; //decoded on receive, see GetSerialNumber()
		break;
	case VEBusDefinition::GetSetDeviceState:
		if (data.responseData.size() != 11) {
			if (_logLevel >= LogLevel::Warning) _log.printf("GetSetDeviceState wrong size %d\n", data.responseData.size());
			break;
		}
		callResponseCb = true;
		responseData.dataType = ResponseDataType::unsignedInteger;
		if (data.responseData[7] == 9) responseData.valueUint32 = data.responseData[7] + data.responseData[8];
		else responseData.valueUint32 = data.responseData[7];
		break;
	case VEBusDefinition::ReadRAMVar:
	{
		//Answer: 83 83 FE nr 00 id 85 w0lo w0hi ... w(n-1)lo w(n-1)hi cs FF
		uint8_t count = data.addressCount ? data.addressCount : 1;
		if (data.responseData.size() != (size_t)(9 + 2 * count)) {
			if (_logLevel >= LogLevel::Warning) _log.printf("ReadRAMVar wrong size %d (%d values)\n", data.responseData.size(), count);
			break;
		}
		if (data.addressCount == 0) data.addresses[0] = data.address;
		callResponseCb = true;
		responseData.valueCount = count;
		for (uint8_t i = 0; i < count; i++)
			convertRamValue(data.addresses[i], data.responseData[7 + 2 * i], data.responseData[8 + 2 * i], responseData.values[i]);
		responseData.address = responseData.values[0].address;
		responseData.valueFloat = responseData.values[0].valueFloat;
		responseData.valueUint32 = responseData.values[0].valueUint32;
		responseData.valueint32 = responseData.values[0].valueint32;
		responseData.dataType = responseData.values[0].dataType;
		break;
	}
	case VEBusDefinition::ReadSetting:
	{
		if (data.responseData.size() != 11) {
			if (_logLevel >= LogLevel::Warning) _log.printf("ReadSetting wrong size %d\n", data.responseData.size());
			break;
		}
		callResponseCb = true;
		uint16_t rawValue;
		rawValue = ((uint16_t)data.responseData[8] << 8) | data.responseData[7];
		//setting without an entry in the conversion table: raw value
		if (data.address >= Settings::SizeOfSettingsStruct)
		{
			responseData.dataType = ResponseDataType::unsignedInteger;
			responseData.valueUint32 = rawValue;
			break;
		}
		responseData.dataType = _settingInfoList[data.address].dataType;
		if (!_settingInfoList[data.address].available) break;
		switch (_settingInfoList[data.address].dataType)
		{
		case VEBusDefinition::none:
			break;
		case VEBusDefinition::floatingPoint:
			responseData.valueFloat = convertSettingToValue((Settings)data.address, rawValue);
			break;
		case VEBusDefinition::unsignedInteger:
			responseData.valueUint32 = rawValue;
			break;
		default:
			break;
		}
		
		break;
	}
	case VEBusDefinition::WriteRAMVar:
	case VEBusDefinition::WriteSetting:
	case VEBusDefinition::WriteData:
		//the matching response code (0x87/0x88) is the confirmation
		callResponseCb = true;
		break;
	case VEBusDefinition::GetSettingInfo:
		if (data.responseData.size() != 20) {
			if (_logLevel >= LogLevel::Warning) _log.printf("GetSettingInfo wrong size %d\n", data.responseData.size());
			break;
		}
		saveSettingInfoData(data);
		callResponseCb = true;
		break;
	case VEBusDefinition::GetRAMVarInfo:
		if (data.responseData.size() != 13) {
			if (_logLevel >= LogLevel::Warning) _log.printf("GetRAMVarInfo wrong size %d\n", data.responseData.size());
			break;
		}
		saveRamVarInfoData(data);
		callResponseCb = true;
		break;
	case VEBusDefinition::WriteViaID:
		break;
	case VEBusDefinition::ReadSnapShot:
		break;
	default:
		break;
	}

	//exactly one callback per request: an unusable answer is reported as error
	if (!callResponseCb)
	{
		responseData.success = false;
		responseData.error = RequestError::ResponseError;
	}
	dispatchResponse(responseData);

	if (_logLevel < LogLevel::Debug) return;
	_log.printf("Res: ");
	for (uint32_t j = 0; j < data.responseData.size(); j++) _log.printf("%02X ", data.responseData[j]);
	_log.println();
}

void VEBus::saveSettingInfoData(Data& data)
{
	SettingInfo settingInfo = (data.address < Settings::SizeOfSettingsStruct) ? _settingInfoList[data.address] : SettingInfo{};
	settingInfo.available = true;
	if (settingInfo.dataType == ResponseDataType::none) settingInfo.dataType = ResponseDataType::floatingPoint;
	settingInfo.Scale = ((int16_t)data.responseData[8] << 8) | data.responseData[7];
	settingInfo.Offset = ((int16_t)data.responseData[10] << 8) | data.responseData[9];
	settingInfo.Default = ((uint16_t)data.responseData[12] << 8) | data.responseData[11];
	settingInfo.Minimum = ((uint16_t)data.responseData[14] << 8) | data.responseData[13];
	settingInfo.Maximum = ((uint16_t)data.responseData[16] << 8) | data.responseData[15];
	settingInfo.AccessLevel = data.responseData[17];
	if (data.address < Settings::SizeOfSettingsStruct) _settingInfoList[data.address] = settingInfo;

	if (_logLevel < LogLevel::Debug) return;
	_log.printf("SettingInfo %d, sc: %d, offset: %d, default: %d, min: %d, max: %d, access: %d\n", data.address, settingInfo.Scale, settingInfo.Offset, settingInfo.Default, settingInfo.Minimum, settingInfo.Maximum, settingInfo.AccessLevel);
}

void VEBus::saveRamVarInfoData(Data& data)
{
	RAMVarInfo ramVarInfo = (data.address < RamVariables::SizeOfRamVarStruct) ? _ramVarInfoList[data.address] : RAMVarInfo{};
	ramVarInfo.available = true;
	if (ramVarInfo.dataType == ResponseDataType::none) ramVarInfo.dataType = ResponseDataType::floatingPoint;
	ramVarInfo.Scale = ((int16_t)data.responseData[8] << 8) | data.responseData[7];
	ramVarInfo.Offset = ((int16_t)data.responseData[10] << 8) | data.responseData[9];
	if (data.address < RamVariables::SizeOfRamVarStruct) _ramVarInfoList[data.address] = ramVarInfo;

	if (_logLevel < LogLevel::Debug) return;
	_log.printf("RamVarInfo %d, sc: %d, offset: %d\n", data.address, ramVarInfo.Scale, ramVarInfo.Offset);
}

void VEBus::garbageCollector()
{
	std::vector<Data> timeouts;

	{
		MutexLock lock(_semaphoreDataFifo);
		for (auto it = _dataFifo.begin(); it != _dataFifo.end();)
		{
			if (vebusMillis() - it->sentTimeMs > RESPONSE_TIMEOUT)
			{
				if (_logLevel >= LogLevel::Warning) _log.printf("Timeout id: %d command %d resend count: %d\n", it->id, it->command, it->resendCount);
				//A sent assistant write is not repeated: the word may have been changed
				//meanwhile (bit write: by another master), report the timeout instead
				if (it->resendCount >= MAX_RESEND || (it->origin == DataOrigin::AssistantWrite && it->IsSent)) {
					timeouts.push_back(*it);
					it = _dataFifo.erase(it);
					if (_logLevel >= LogLevel::Warning) _log.println("The message is deleted.");
					continue;
				}
				else {
					it->resendCount++;
					it->IsSent = false;
					it->sentTimeMs = vebusMillis();
					++it;
					continue;
				}
			}
			else ++it;
		}
	}

	for (auto& data : timeouts) notifyFailed(data, RequestError::Timeout);
}

void VEBus::logging()
{
	if (_logLevel < LogLevel::Debug) return;

	{
		MutexLock lock(_semaphoreDataFifo);
		if (!_dataFifo.empty() && _dataFifo[0].IsSent && !_dataFifo[0].IsLogged)
		{
			_dataFifo[0].IsLogged = true;
			_log.printf("Req: ");
			for (uint32_t i = 0; i < _dataFifo[0].requestData.size(); i++) _log.printf("%02X ", _dataFifo[0].requestData[i]);
			_log.println();
		}
	}

	if (_masterMultiLedNewData && !_masterMultiLedLogged) {
		{
			MutexLock lock(_semaphoreStatus);
			_masterMultiLedLogged = true;
		}
		_log.println("new _masterMultiLed data");
	}

	if (_multiPlusStatusNewData && !_multiPlusStatusLogged) {
		{
			MutexLock lock(_semaphoreStatus);
			_multiPlusStatusLogged = true;
		}
		_log.println("new _multiPlusStatus data");
	}
}


//------------------------------------------------------------------------------
// Assistant RAM
//
// The assistant list is built on demand: a request for an unknown assistant ID
// is kept in _assistantPending and the scan continues (one ID_Size word per
// step) until the ID is found or the end of the records is reached.
// All assistant state is only changed in the user context (API calls and
// Maintain()), never in the communication task.
//------------------------------------------------------------------------------

#define MAX_ASSISTANT_PENDING 10
#define ASSISTANT_SYNC_LOST_MS 1000

VEBus::RequestResult VEBus::ReadAssistantRam(uint16_t assistantId, uint8_t index)
{
	AssistantRequest request;
	request.assistantId = assistantId;
	request.index = index;
	request.write = false;
	return addAssistantRequest(request);
}

VEBus::RequestResult VEBus::WriteAssistantRam(uint16_t assistantId, uint8_t index, int16_t rawValue, bool eeprom)
{
	AssistantRequest request;
	request.assistantId = assistantId;
	request.index = index;
	request.write = true;
	request.value = rawValue;
	request.eeprom = eeprom;
	return addAssistantRequest(request);
}

VEBus::RequestResult VEBus::ReadAssistantRamBlock(uint16_t assistantId, uint8_t index, uint8_t count, uint8_t instance)
{
	if (count == 0) return { 0, RequestError::OutsideLowerRange };
	if (count > MaxReadRamVariables) return { 0, RequestError::OutsideUpperRange };
	AssistantRequest request;
	request.assistantId = assistantId;
	request.index = index;
	request.count = count;
	request.instance = instance;
	return addAssistantRequest(request);
}

VEBus::RequestResult VEBus::WriteAssistantRamChecked(uint16_t assistantId, uint8_t index, int16_t rawValue,
	uint8_t expectedSize, uint8_t instance, bool onlyWithoutOtherMaster)
{
	AssistantRequest request;
	request.onlyAlone = onlyWithoutOtherMaster;
	request.assistantId = assistantId;
	request.index = index;
	request.write = true;
	request.value = rawValue;
	request.checked = true;
	request.expectedSize = expectedSize;
	request.instance = instance;
	return addAssistantRequest(request);
}

VEBus::RequestResult VEBus::WriteAssistantRamBits(uint16_t assistantId, uint8_t index, uint16_t mask, uint16_t bits,
	uint8_t expectedSize, uint8_t instance, bool onlyWithoutOtherMaster)
{
	if (mask == 0) return { 0, RequestError::OutsideLowerRange };
	AssistantRequest request;
	request.onlyAlone = onlyWithoutOtherMaster;
	request.assistantId = assistantId;
	request.index = index;
	request.write = true;
	request.mask = mask;
	request.bits = bits;
	request.checked = true;
	request.expectedSize = expectedSize;
	request.instance = instance;
	return addAssistantRequest(request);
}

void VEBus::SetAssistantConflictWindow(uint32_t windowMs)
{
	AssistantLock lock(_semaphoreAssistant);
	_conflictWindowMs = windowMs;
}

VEBus::RequestResult VEBus::ScanAssistants()
{
	AssistantRequest request;
	request.scanOnly = true;
	return addAssistantRequest(request);
}

bool VEBus::GetAssistant(uint16_t assistantId, AssistantRecord& record, uint8_t instance)
{
	AssistantLock lock(_semaphoreAssistant);
	AssistantRecord* found = _assistantList.Find(assistantId, instance);
	if (found == nullptr) return false;
	record = *found;
	return true;
}

const char* VEBus::AssistantName(uint16_t assistantId)
{
	switch (assistantId)
	{
	case 0: return "system record";
	case 1: return "AC current sensor";
	case ASSISTANT_ID_HUB4: return "Hub-4";
	case ASSISTANT_ID_ESS: return "ESS";
	case 10: return "ESS (second record)";
	default: return nullptr;
	}
}

uint32_t VEBus::GetDeviceRestartCount()
{
	AssistantLock lock(_semaphoreAssistant);
	return _deviceRestartCount;
}

float VEBus::GetAcFrequency(uint32_t maxAgeMs)
{
	uint32_t seenMs = _acPeriodMs;
	uint16_t period = _acPeriod;
	if (seenMs == 0 || period == 0 || (vebusMillis() - seenMs) > maxAgeMs) return 0;
	//period in ticks of 0.4 us
	return 2500000.0f / period;
}

VEBus::RequestResult VEBus::SetEssSetpoint(int16_t watts)
{
	return WriteAssistantRam(ASSISTANT_ID_ESS, ESS_RAM_SETPOINT, watts, false);
}

void VEBus::SetAssistantValidateInterval(int32_t intervalMs)
{
	AssistantLock lock(_semaphoreAssistant);
	_assistantValidateIntervalMs = intervalMs;
}

int32_t VEBus::GetAssistantValidateInterval()
{
	return _assistantValidateIntervalMs;
}

void VEBus::InvalidateAssistants()
{
	AssistantLock lock(_semaphoreAssistant);
	invalidateAssistantsLocked();
	processAssistantPending();
}

std::vector<AssistantRecord> VEBus::GetAssistants()
{
	AssistantLock lock(_semaphoreAssistant);
	return _assistantList.Records();
}

bool VEBus::IsAssistantListComplete()
{
	AssistantLock lock(_semaphoreAssistant);
	return _assistantList.IsComplete();
}

VEBus::RequestResult VEBus::addAssistantRequest(AssistantRequest& request)
{
	if (_listenOnly) return { 0, RequestError::ListenOnly };
	AssistantLock lock(_semaphoreAssistant);
	if (_assistantPending.size() >= MAX_ASSISTANT_PENDING) return { 0, RequestError::FifoFull };
	handleAssistantReset();
	if (!getNextFreeId_1(request.id)) return { 0, RequestError::FifoFull };
	request.queuedMs = vebusMillis();

	_assistantPending.push_back(request);
	processAssistantPending();
	return { request.id, RequestError::Success };
}

//Must be called with _semaphoreAssistant taken
void VEBus::processAssistantPending()
{
	bool needScan = false;

	for (size_t i = 0; i < _assistantPending.size();)
	{
		AssistantRequest request = _assistantPending[i];

		if (request.scanOnly)
		{
			if (!_assistantList.IsComplete())
			{
				needScan = true;
				i++;
				continue;
			}
			_assistantPending.erase(_assistantPending.begin() + i);
			ResponseData responseData;
			responseData.id = request.id;
			responseData.command = WinmonCommand::ReadRAMVar;
			responseData.valueUint32 = (uint32_t)_assistantList.Records().size();
			responseData.valueint32 = (int32_t)responseData.valueUint32;
			responseData.dataType = ResponseDataType::unsignedInteger;
			_assistantResults.push_back(responseData);
			continue;
		}

		AssistantRecord* record = _assistantList.Find(request.assistantId, request.instance);

		if (record == nullptr)
		{
			if (_assistantList.IsComplete())
			{
				failPendingAssistantRequest(i, RequestError::AssistantNotFound);
				continue;
			}
			needScan = true;
			i++;
			continue;
		}

		uint8_t address;
		if (!VEBusAssistantList::RamAddress(*record, request.index, address)
			|| (request.index + request.count) > record->size)
		{
			failPendingAssistantRequest(i, RequestError::OutsideUpperRange);
			continue;
		}

		if (request.write && !request.validated && (request.checked || assistantValidationDue(*record)))
		{
			bool running = false;
			for (auto header : _assistantValidating) if (header == record->header) running = true;
			if (!running) queueAssistantValidate(*record);
			i++;
			continue;
		}

		//checked after the header read, so a stale list does not decide
		if (request.expectedSize != 0 && record->size != request.expectedSize)
		{
			failPendingAssistantRequest(i, RequestError::AssistantChanged);
			continue;
		}

		//one read-modify-write per word at a time
		if (request.mask != 0 && assistantBitsBusy(address))
		{
			i++;
			continue;
		}

		if (request.write && writeBlocked(request, address))
		{
			failPendingAssistantRequest(i, RequestError::WriteConflict);
			continue;
		}

		_assistantPending.erase(_assistantPending.begin() + i);
		queueAssistantAccess(request, address);
	}

	if (needScan && !_assistantScanRunning) queueAssistantScanStep();
}

bool VEBus::writeBlocked(const AssistantRequest& request, uint8_t address)
{
	if (foreignWriteRecent(address)) return true;
	if (!request.onlyAlone) return false;
	return IsForeignMasterActive();
}

bool VEBus::assistantBitsBusy(uint8_t address)
{
	MutexLock lock(_semaphoreDataFifo);
	for (const auto& element : _dataFifo)
	{
		if (element.origin != DataOrigin::Normal && element.assistant.mask != 0 && element.address == address) return true;
	}
	return false;
}

void VEBus::queueAssistantScanStep()
{
	Data data;
	//no free id: try again on the next request
	if (!prepareRequest(data, WinmonCommand::ReadRAMVar, _assistantList.NextAddress(), 0x85)) return;
	data.origin = DataOrigin::AssistantScan;
	prepareCommandReadMultiRAMVar(data.requestData, data.id, &data.address, 1);
	addOrUpdateFifo(std::move(data), false);
	_assistantScanRunning = true;
}

void VEBus::queueAssistantValidate(const AssistantRecord& record)
{
	Data data;
	if (!prepareRequest(data, WinmonCommand::ReadRAMVar, record.header, 0x85)) return;
	data.origin = DataOrigin::AssistantValidate;
	data.assistant.assistantId = record.id;
	prepareCommandReadMultiRAMVar(data.requestData, data.id, &data.address, 1);
	addOrUpdateFifo(std::move(data), false);
	_assistantValidating.push_back(record.header);
}

void VEBus::queueAssistantAccess(const AssistantRequest& request, uint8_t address)
{
	Data data;
	data.id = request.id;
	data.assistant = request;
	data.responseExpected = true;
	data.address = address;

	if (request.write && request.mask == 0)
	{
		data.origin = DataOrigin::AssistantWrite;
		data.command = WinmonCommand::WriteRAMVar;
		data.expectedResponseCode = 0x87;
		prepareCommandWriteViaID(data.requestData, data.id, data.command, address, (uint16_t)request.value,
			request.eeprom ? StorageType::Eeprom : StorageType::NoEeprom);
		addOrUpdateFifo(std::move(data));   //a newer value replaces an older one that is not yet sent
	}
	else
	{
		data.origin = DataOrigin::AssistantRead;
		data.command = WinmonCommand::ReadRAMVar;
		data.expectedResponseCode = 0x85;
		//a bit write starts with the read of the word
		uint8_t count = request.write ? 1 : request.count;
		uint8_t addresses[MaxReadRamVariables];
		for (uint8_t i = 0; i < count; i++) addresses[i] = (uint8_t)(address + i);
		prepareCommandReadMultiRAMVar(data.requestData, data.id, addresses, count);
		addOrUpdateFifo(std::move(data), false);
	}
}

AssistantRecord* VEBus::findAssistantRecord(uint16_t assistantId, uint8_t header)
{
	AssistantRecord* record = nullptr;
	for (uint8_t i = 0; (record = _assistantList.Find(assistantId, i)) != nullptr; i++)
	{
		if (record->header == header) break;
	}
	return record;
}

//The header was just read: also valid for the waiting requests of this record
void VEBus::setAssistantValidated(AssistantRecord& record)
{
	record.validated = true;
	record.lastValidatedMs = vebusMillis();
	for (auto& request : _assistantPending)
	{
		if (_assistantList.Find(request.assistantId, request.instance) == &record) request.validated = true;
	}
}

void VEBus::endAssistantValidate(uint8_t header)
{
	for (size_t i = 0; i < _assistantValidating.size(); i++)
	{
		if (_assistantValidating[i] == header) { _assistantValidating.erase(_assistantValidating.begin() + i); break; }
	}
}

bool VEBus::assistantValidationDue(const AssistantRecord& record)
{
	if (_assistantValidateIntervalMs < 0) return false;
	if (_assistantValidateIntervalMs == 0) return true;
	if (!record.validated) return true;
	return (vebusMillis() - record.lastValidatedMs) > (uint32_t)_assistantValidateIntervalMs;
}

void VEBus::handleAssistantResponse(Data& data)
{
	AssistantLock lock(_semaphoreAssistant);

	uint16_t raw = 0;
	if (data.origin != DataOrigin::AssistantWrite)
	{
		//ReadRAMVar answer: 83 83 FE nr 00 id 85 lo hi ... cs FF
		size_t words = (data.origin == DataOrigin::AssistantRead && !data.assistant.write) ? data.assistant.count : 1;
		if (data.responseData.size() != 9 + 2 * words)
		{
			if (_logLevel >= LogLevel::Warning) _log.printf("Assistant ReadRAMVar wrong size %d\n", data.responseData.size());
			handleAssistantFailure(data, RequestError::ResponseError);
			return;
		}
		raw = ((uint16_t)data.responseData[8] << 8) | data.responseData[7];
	}

	switch (data.origin)
	{
	case DataOrigin::AssistantScan:
	{
		_assistantScanRunning = false;
		auto result = _assistantList.AddScanWord(data.address, raw);
		AssistantRecord* record = findAssistantRecord(VEBusAssistantList::IdFromWord(raw), data.address);
		if ((result != VEBusAssistantList::Ignored) && (record != nullptr))
		{
			setAssistantValidated(*record);
			if (_logLevel >= LogLevel::Information)
				_log.printf("Assistant ID %u at RAM %u, size %u\n", record->id, record->header, record->size);
		}
		processAssistantPending();
		break;
	}
	case DataOrigin::AssistantValidate:
	{
		endAssistantValidate(data.address);
		AssistantRecord* record = findAssistantRecord(data.assistant.assistantId, data.address);
		if (record != nullptr && VEBusAssistantList::HeaderMatches(*record, raw))
		{
			setAssistantValidated(*record);
		}
		else
		{
			//Assistant order or size changed -> rebuild the list
			if (_logLevel >= LogLevel::Warning) _log.printf("Assistant header at RAM %u changed (0x%04X), rescan\n", data.address, raw);
			invalidateAssistantsLocked();
		}
		processAssistantPending();
		break;
	}
	case DataOrigin::AssistantRead:
	case DataOrigin::AssistantWrite:
	{
		//Read part of a bit write: change the bits and write the word
		if (data.origin == DataOrigin::AssistantRead && data.assistant.write)
		{
			AssistantRequest request = data.assistant;
			request.value = (int16_t)((raw & ~request.mask) | (request.bits & request.mask));
			if (writeBlocked(request, data.address))
			{
				failAssistantRequest(request, RequestError::WriteConflict);
				processAssistantPending();
				break;
			}
			Data write;
			write.id = request.id;
			write.assistant = request;
			write.origin = DataOrigin::AssistantWrite;
			write.responseExpected = true;
			write.address = data.address;
			write.command = WinmonCommand::WriteRAMVar;
			write.expectedResponseCode = 0x87;
			prepareCommandWriteViaID(write.requestData, write.id, write.command, data.address, (uint16_t)request.value, StorageType::NoEeprom);
			addOrUpdateFifo(std::move(write), false);
			break;
		}

		ResponseData responseData;
		responseData.id = data.id;
		responseData.command = data.command;
		responseData.address = data.address;
		if (data.origin == DataOrigin::AssistantRead)
		{
			responseData.valueUint32 = raw;
			responseData.valueint32 = (int16_t)raw;
			responseData.dataType = ResponseDataType::signedInteger;
			responseData.valueCount = data.assistant.count;
			for (uint8_t i = 0; i < data.assistant.count; i++)
			{
				uint16_t word = ((uint16_t)data.responseData[8 + 2 * i] << 8) | data.responseData[7 + 2 * i];
				responseData.values[i].address = (uint8_t)(data.address + i);
				responseData.values[i].valueUint32 = word;
				responseData.values[i].valueint32 = (int16_t)word;
				responseData.values[i].dataType = ResponseDataType::signedInteger;
			}
		}
		else
		{
			responseData.valueUint32 = (uint16_t)data.assistant.value;
			responseData.valueint32 = data.assistant.value;
		}
		dispatchResponse(responseData);
		//a waiting bit write of the same word can start now
		processAssistantPending();
		break;
	}
	default:
		break;
	}
}

void VEBus::handleAssistantFailure(Data& data, RequestError error)
{
	AssistantLock lock(_semaphoreAssistant);

	//Dropped or replaced scan/validate reads: the waiting requests stay queued
	if ((error == RequestError::AssistantChanged || error == RequestError::Superseded)
		&& (data.origin == DataOrigin::AssistantScan || data.origin == DataOrigin::AssistantValidate)) return;

	switch (data.origin)
	{
	case DataOrigin::AssistantScan:
	{
		_assistantScanRunning = false;
		if (error == RequestError::ResponseError)
		{
			//RAM ID not supported -> treat as end of the assistant records
			_assistantList.AddScanWord(data.address, 0);
			processAssistantPending();
			break;
		}
		//Timeout: requests waiting for the scan fail, the next request starts the scan again
		for (size_t i = 0; i < _assistantPending.size();)
		{
			if (_assistantPending[i].scanOnly
				|| _assistantList.Find(_assistantPending[i].assistantId, _assistantPending[i].instance) == nullptr)
			{
				failPendingAssistantRequest(i, error);
				continue;
			}
			i++;
		}
		break;
	}
	case DataOrigin::AssistantValidate:
	{
		endAssistantValidate(data.address);
		for (size_t i = 0; i < _assistantPending.size();)
		{
			AssistantRecord* record = _assistantList.Find(_assistantPending[i].assistantId, _assistantPending[i].instance);
			if (_assistantPending[i].write && record != nullptr && record->header == data.address)
			{
				failPendingAssistantRequest(i, error);
				continue;
			}
			i++;
		}
		break;
	}
	case DataOrigin::AssistantRead:
	case DataOrigin::AssistantWrite:
	{
		AssistantRequest request = data.assistant;
		uint8_t code = (error == RequestError::ResponseError && data.responseData.size() > 6) ? data.responseData[6] : 0;
		//A write is never repeated after an error answer: only discard the list
		if (error == RequestError::ResponseError && request.write)
		{
			if (_logLevel >= LogLevel::Warning) _log.printf("Assistant write RAM %u rejected (0x%02X)\n", data.address, code);
			invalidateAssistantsLocked();
			failAssistantRequest(request, error, code);
		}
		//Error answer to a read: the address is probably wrong -> rescan once and try again
		else if (error == RequestError::ResponseError && !request.retried)
		{
			if (_logLevel >= LogLevel::Warning) _log.printf("Assistant access RAM %u failed, rescan\n", data.address);
			invalidateAssistantsLocked();
			request.retried = true;
			_assistantPending.push_back(request);
		}
		else
		{
			failAssistantRequest(request, error, code);
		}
		//scans again if the list was discarded; a bit write waiting for this word can start now
		processAssistantPending();
		break;
	}
	default:
		break;
	}
}

void VEBus::failAssistantRequest(const AssistantRequest& request, RequestError error, uint8_t responseCode)
{
	ResponseData responseData;
	responseData.id = request.id;
	responseData.command = (uint8_t)(request.write ? WinmonCommand::WriteRAMVar : WinmonCommand::ReadRAMVar);
	responseData.success = false;
	responseData.error = error;
	responseData.responseCode = responseCode;
	_assistantResults.push_back(responseData);
}

//Removes a waiting request (_assistantPending[index]) and reports it as failed
void VEBus::failPendingAssistantRequest(size_t index, RequestError error)
{
	failAssistantRequest(_assistantPending[index], error);
	_assistantPending.erase(_assistantPending.begin() + index);
}

void VEBus::drainAssistantResults()
{
	std::vector<ResponseData> results;
	{
		AssistantLock lock(_semaphoreAssistant);
		results.swap(_assistantResults);
	}
	for (auto& result : results) dispatchResponse(result);
}

//Removes the queued and unanswered assistant messages: their RAM IDs come from a
//list that is no longer valid, they must not be (re)sent. Reported by Maintain().
void VEBus::dropAssistantMessages()
{
	MutexLock lock(_semaphoreDataFifo);
	for (auto it = _dataFifo.begin(); it != _dataFifo.end();)
	{
		if (it->origin == DataOrigin::Normal) { ++it; continue; }
		_failedNotifications.push_back(std::make_pair(*it, RequestError::AssistantChanged));
		it = _dataFifo.erase(it);
	}
}

//Communication task: must not take _semaphoreAssistant or call callbacks. The
//messages are dropped at once (before the next sync), the list in Maintain().
void VEBus::onDeviceRestart()
{
	//The flag first (under the FIFO lock): from now on addOrUpdateFifo() refuses
	//assistant messages that Maintain() may still build from the old list
	{
		MutexLock lock(_semaphoreDataFifo);
		_assistantReset = true;
	}
	dropAssistantMessages();
}

void VEBus::handleAssistantReset()
{
	AssistantLock lock(_semaphoreAssistant);
	if (!_assistantReset.exchange(false)) return;
	if (_logLevel >= LogLevel::Warning) _log.println("Device restart or assistant upload, assistant list discarded");
	_deviceRestartCount++;
	invalidateAssistantsLocked();
	clearObservedRam();
	processAssistantPending();   //waiting requests scan again
}

//A request that waits for a scan or a header check must not wait forever
void VEBus::checkAssistantPendingTimeout()
{
	AssistantLock lock(_semaphoreAssistant);
	for (size_t i = 0; i < _assistantPending.size();)
	{
		if ((vebusMillis() - _assistantPending[i].queuedMs) <= (uint32_t)(3 * RESPONSE_TIMEOUT)) { i++; continue; }
		failPendingAssistantRequest(i, RequestError::Timeout);
	}
}

//Must be called with _semaphoreAssistant taken
void VEBus::invalidateAssistantsLocked()
{
	dropAssistantMessages();
	_assistantList.Clear();
	_assistantValidating.clear();
	_assistantScanRunning = false;
	for (auto& request : _assistantPending) request.validated = false;
}

//The device is gone: its next frames are reported again, also with unchanged values
void VEBus::resetReceivedFlags()
{
	MutexLock lock(_semaphoreStatus);
	_dcInfoReceived = false;
	_masterMultiLedReceived = false;
	_chargerConditionReceived = false;
	_batteryConditionReceived = false;
	_multiPlusStatus.ConditionValid = false;
	_multiPlusStatus.TempValid = false;
	_multiPlusStatus.BatteryConditionValid = false;
	_acInfoReport = 0xFFFF;
}

void VEBus::checkAssistantSync()
{
	uint32_t lastSync = _lastSyncMs;
	if (lastSync == 0) return;

	bool lost = (vebusMillis() - lastSync) > ASSISTANT_SYNC_LOST_MS;
	if (lost && !_assistantSyncLost)
	{
		resetReceivedFlags();
		//The device probably restarted (e.g. after a configuration change)
		AssistantLock lock(_semaphoreAssistant);
		if (_logLevel >= LogLevel::Warning) _log.println("VE.Bus sync lost, assistant list discarded");
		_deviceRestartCount++;
		invalidateAssistantsLocked();
		clearObservedRam();
	}
	//the device is back: waiting requests scan again
	else if (!lost && _assistantSyncLost)
	{
		AssistantLock lock(_semaphoreAssistant);
		processAssistantPending();
	}
	_assistantSyncLost = lost;

	//Another master read a header of our list with another content (after our check)
	AssistantLock lock(_semaphoreAssistant);
	for (const auto& record : _assistantList.Records())
	{
		uint16_t raw = 0;
		uint32_t ageMs = 0;
		if (!record.validated || !GetObservedRam(record.header, raw, ageMs)) continue;
		if (ageMs >= (vebusMillis() - record.lastValidatedMs)) continue;
		if (VEBusAssistantList::HeaderMatches(record, raw)) continue;
		if (_logLevel >= LogLevel::Warning) _log.printf("Assistant header at RAM %u changed (seen from another master)\n", record.header);
		invalidateAssistantsLocked();
		break;
	}
}

//--- Passive observer (assistant RAM accesses of another master) ---

//A GX device gets its answer within a few 10 ms
#define OBSERVED_ANSWER_TIMEOUT_MS 1000

//Request of another master (destuffed): xx F7 FE nr 00 id cmd <args> cs FF
//Runs on core VEBUS_TASK_CORE
void VEBus::observeRequest(const std::vector<uint8_t>& buffer)
{
	if ((buffer.size() < 10) || (buffer[2] != DATA_FRAME) || (buffer[4] != 0x00)) return;

	ObservedRequest request;
	request.used = true;
	request.id = buffer[5];
	request.command = buffer[6];
	request.timeMs = vebusMillis();
	bool relevant = false;

	if (request.command == WinmonCommand::ReadRAMVar)
	{
		size_t count = buffer.size() - 9;
		if (count <= MaxReadRamVariables)
		{
			request.count = (uint8_t)count;
			for (size_t i = 0; i < count; i++)
			{
				request.addresses[i] = buffer[7 + i];
				if (request.addresses[i] >= VEBusAssistantList::StartAddress) relevant = true;
			}
		}
	}
	//37 flags address lo hi; flags bit 0 set = setting, not a RAM variable
	else if ((request.command == WinmonCommand::WriteViaID) && (buffer.size() == 13) && ((buffer[7] & 0x01) == 0))
	{
		request.count = 1;
		request.addresses[0] = buffer[8];
		request.value = ((uint16_t)buffer[10] << 8) | buffer[9];
		relevant = buffer[8] >= VEBusAssistantList::StartAddress;
	}

	//Reuse the slot of this id (a new request replaces the old one), else a free
	//or the oldest one
	ObservedRequest* slot = nullptr;
	for (auto& entry : _observedRequests)
	{
		if (entry.used && entry.id == request.id) { slot = &entry; break; }
	}
	if (!relevant)
	{
		//The id now belongs to another request: its answer must not be assigned
		if (slot != nullptr) slot->used = false;
		return;
	}
	if (slot == nullptr)
	{
		slot = &_observedRequests[0];
		for (auto& entry : _observedRequests)
		{
			if (!entry.used) { slot = &entry; break; }
			if ((request.timeMs - entry.timeMs) > (request.timeMs - slot->timeMs)) slot = &entry;
		}
	}
	*slot = request;
}

//Answer of the device: 83 83 FE nr 00 id code <data> cs FF
//Runs on core VEBUS_TASK_CORE
void VEBus::observeAnswer(const std::vector<uint8_t>& buffer)
{
	if (buffer.size() < 9) return;

	for (auto& entry : _observedRequests)
	{
		if (!entry.used || entry.id != buffer[5]) continue;
		entry.used = false;
		if ((vebusMillis() - entry.timeMs) > OBSERVED_ANSWER_TIMEOUT_MS) return;

		if ((entry.command == WinmonCommand::ReadRAMVar) && (buffer[6] == 0x85) && (buffer.size() == (size_t)(9 + 2 * entry.count)))
		{
			for (size_t i = 0; i < entry.count; i++)
			{
				storeObservedRam(entry.addresses[i], ((uint16_t)buffer[8 + 2 * i] << 8) | buffer[7 + 2 * i]);
			}
		}
		else if ((entry.command == WinmonCommand::WriteViaID) && (buffer[6] == 0x87))
		{
			storeObservedRam(entry.addresses[0], entry.value);
			storeForeignWrite(entry.addresses[0]);
		}
		return;
	}
}

void VEBus::storeObservedRam(uint8_t ramId, uint16_t raw)
{
	if (ramId < VEBusAssistantList::StartAddress) return;
	size_t i = ramId - VEBusAssistantList::StartAddress;
	uint32_t now = seenNow();
	MutexLock lock(_semaphoreStatus);
	_observedRam[i] = raw;
	_observedRamMs[i] = now;
}

void VEBus::storeForeignWrite(uint8_t ramId)
{
	if (ramId < VEBusAssistantList::StartAddress) return;
	uint32_t now = seenNow();
	MutexLock lock(_semaphoreStatus);
	_foreignWriteMs[ramId - VEBusAssistantList::StartAddress] = now;
}

bool VEBus::foreignWriteRecent(uint8_t ramId)
{
	if (_conflictWindowMs == 0 || ramId < VEBusAssistantList::StartAddress) return false;
	MutexLock lock(_semaphoreStatus);
	uint32_t writtenMs = _foreignWriteMs[ramId - VEBusAssistantList::StartAddress];
	return writtenMs != 0 && (vebusMillis() - writtenMs) <= _conflictWindowMs;
}

void VEBus::clearObservedRam()
{
	MutexLock lock(_semaphoreStatus);
	for (auto& ms : _observedRamMs) ms = 0;
}

bool VEBus::GetObservedRam(uint8_t ramId, uint16_t& raw, uint32_t& ageMs)
{
	if (ramId < VEBusAssistantList::StartAddress) return false;
	size_t i = ramId - VEBusAssistantList::StartAddress;
	MutexLock lock(_semaphoreStatus);
	if (_observedRamMs[i] == 0) return false;
	raw = _observedRam[i];
	ageMs = vebusMillis() - _observedRamMs[i];
	return true;
}

std::vector<AssistantRecord> VEBus::GetObservedAssistants(bool* complete)
{
	VEBusAssistantList list;
	while (!list.IsComplete())
	{
		uint8_t address = list.NextAddress();
		uint16_t raw = 0;
		uint32_t ageMs = 0;
		if (!GetObservedRam(address, raw, ageMs)) break;
		list.AddScanWord(address, raw);
	}
	if (complete != nullptr) *complete = list.IsComplete();
	return list.Records();
}
