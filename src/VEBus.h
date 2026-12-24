/*
 Name:		VEBus.h
 Created:	07.02.2024 20:07:36
 Author:	nriedle
*/

#ifndef _VEBus_h
#define _VEBus_h

#include "vebus_port.h"

#include <atomic>
#include <functional>
#include <utility>
#include <vector>
#include "VEBusDefinition.h"
#include "VEBusAssistantList.h"
#include "VEBusMessageBuilder.h"
#include "VEBusDataConverter.h"

//Default core and priority of the VE.Bus communication task (can be changed
//per instance in Setup()). Core 1 avoids delays caused by the WiFi stack,
//which runs on core 0. On single core chips (ESP32-C3/S2/...) core 0 is used.
//The task blocks while waiting for data and does not starve loop().
#ifndef VEBUS_TASK_CORE
#define VEBUS_TASK_CORE 1
#endif
#ifndef VEBUS_TASK_PRIORITY
#define VEBUS_TASK_PRIORITY 10
#endif

using namespace VEBusDefinition;

class VEBus : private VEBusMessageBuilder, private VEBusDataConverter
{
public:
    enum LogLevel
    {
        None,
        Warning,
        Information,
        Debug
    };

    enum RequestError
    {
        Success,
        FifoFull,
        OutsideLowerRange,
        OutsideUpperRange,
        ConvertError,
        AssistantNotFound,  //Assistant ID not found in the assistant RAM records
        ResponseError,      //Device answered with an error code or an invalid frame
        Timeout,            //No answer after all resends
        Collision,          //Frame could not be sent (repeated bus collisions)
        ListenOnly,         //Not queued: listen-only mode is on (see SetListenOnly())
        AssistantChanged,   //Device restarted or assistants changed before the answer arrived
        Superseded,         //Replaced by a newer request to the same address before it was sent
        WriteConflict       //Another master wrote this RAM ID recently (SetAssistantConflictWindow())
    };

    //Protocol limit of one ReadRAMVar request (Read(RamVariables*, size))
    static const uint8_t MaxReadRamVariables = 6;

    //One value of a ReadRAMVar answer
    struct RamValue
    {
        uint8_t address = 0;
        float valueFloat = 0;
        uint32_t valueUint32 = 0;
        int32_t valueint32 = 0;
        ResponseDataType dataType = ResponseDataType::none;
    };

    struct ResponseData
    {
        uint8_t id = 0;
        uint8_t command = 0;
        uint8_t address = 0;
        float valueFloat = 0;
        uint32_t valueUint32 = 0;
        int32_t valueint32 = 0;
        ResponseDataType dataType = ResponseDataType::none;
        //false if the request failed, see error
        bool success = true;
        RequestError error = Success;
        //Code of the answer if the device rejected the request (ResponseError), else 0
        uint8_t responseCode = 0;
        //ReadRAMVar only: all values of the answer in request order
        //(values[0] equals address/value*/dataType above)
        uint8_t valueCount = 0;
        RamValue values[MaxReadRamVariables];
    };

    struct Blacklist
    {
        uint8_t value;
        uint8_t at;
    };

    struct Whitelist
    {
        uint8_t value;
        uint8_t at;
    };

    struct RequestResult
    {
        uint8_t id;
        RequestError error;
    };

    friend void communication_task(void* handler_args);

    //uartNum: UART peripheral (1 or 2; UART0 is usually the console).
    //rePin: DE/RE of the RS485 IC (driven by the UART via RTS), -1 for an
    //auto-direction transceiver or a receive-only setup.
    VEBus(int uartNum, int8_t rxPin, int8_t txPin, int8_t rePin);
    ~VEBus();

    //Starts the UART and the communication task.
    //taskCore/taskPriority < 0: VEBUS_TASK_CORE / VEBUS_TASK_PRIORITY.
    //Returns false if the UART could not be set up (e.g. already used by another
    //driver) or the task could not be created.
    bool Setup(bool autostart = true, int taskCore = -1, int taskPriority = -1);
    void Maintain();

    void SetLogLevel(LogLevel level);
    LogLevel GetLogLevel();

    void SetResponseCallback(std::function<void(ResponseData&)> cb);
    void SetReceiveCallback(std::function<void(std::vector<uint8_t>& buffer)> cb);
    void SetReceiveCallback(std::function<void(std::vector<uint8_t>& buffer)> cb, Blacklist* blacklist, size_t size);
    void SetReceiveCallback(std::function<void(std::vector<uint8_t>& buffer)> cb, Whitelist* whitelist, size_t size);

    void StartCommunication();
    void StopCommunication();
    uint32_t GetFifoSize();

    //All requests return a RequestResult. error == Success means the request
    //was queued; id identifies the answer in the response callback (or use
    //WaitForResult()). Every queued request gets exactly one response callback,
    //with success == false and an error if it failed.

    //*Be careful when repeatedly writing EEPROM (loop)
    //*EEPROM writes are limited
    RequestResult WriteViaID(RamVariables variable, int16_t rawValue, bool eeprom = false);
    RequestResult WriteViaID(RamVariables variable, uint16_t rawValue, bool eeprom = false);
    RequestResult WriteViaID(RamVariables variable, float value, bool eeprom = false);

    RequestResult WriteViaID(Settings setting, int16_t rawValue, bool eeprom = false);
    RequestResult WriteViaID(Settings setting, uint16_t rawValue, bool eeprom = false);
    RequestResult WriteViaID(Settings setting, float value, bool eeprom = false);

    //Two step write (address + data). A Multiplus-II (firmware 497) rejected the RAM write
    //frame; will be removed in a later version - use WriteViaID()
    RequestResult Write(Settings setting, uint16_t rawValue);
    RequestResult Write(RamVariables variable, uint16_t rawValue);

    RequestResult Read(RamVariables variable);
    //Up to MaxReadRamVariables (6) variables in one request; the answer has
    //all values from the same moment in ResponseData::values (valueCount = size).
    RequestResult Read(RamVariables* variable, uint8_t size);
    RequestResult Read(Settings setting);

    //Reads scale/offset (settings: also default/min/max) from the device and
    //uses them for all later conversions.
    RequestResult ReadInfo(RamVariables variable);
    RequestResult ReadInfo(Settings setting);
    //RAM variable by address, e.g. assistant RAM (>= 128)
    RequestResult ReadRAMVarInfo(uint8_t address);

    //Pumps Maintain() until the answer of `request` arrives or timeoutMs expires.
    //Call it from the task that calls Maintain() (never from a callback).
    //The response callback is still called.
    ResponseData WaitForResult(RequestResult request, uint32_t timeoutMs = 1000);

    void SetSwitch(SwitchState state);

    //AC input current limit like a GX device sets it (switch frame 0x3F): takes effect
    //within a second, RAM only (no EEPROM write), no response from the device - check
    //it with the LED broadcast (MasterMultiLed::ActualInputCurrentLimitA). The device
    //clamps to its own minimum/maximum. Returns id 0 on success.
    //Errors: OutsideLowerRange (< 0), OutsideUpperRange (> 6553.5 A), ListenOnly.
    RequestResult SetInputCurrentLimit(float amps);

    //--- DVCC without a GX device (EXPERIMENTAL, not tested on a device) ---
    //The frames a GX device sends to pass BMS data to the Multiplus, byte for byte as
    //captured from a Cerbo GX. No response; send them periodically
    //(a GX sends voltage and limits about every 1.7 s, the SoC about every 10 s).
    //Errors: OutsideLowerRange / OutsideUpperRange, ListenOnly.
    RequestResult SendBatteryVoltage(float volts);                          //3D 10
    RequestResult SendDvccLimits(float chargeVoltage, float chargeCurrent,
                                 float dischargeVoltage, float dischargeCurrent); //3D 0F
    RequestResult SendStateOfCharge(float percent);                         //38 04

    //--- Info requests (MK2 'F' 0 / 1, frame 0x21) ---
    //A Multiplus sends its info frames 0x20 (DC voltage/currents, AC mains/inverter
    //values) only when asked; a GX device asks several times per second. Without a GX
    //send these periodically. The answer arrives as a normal info frame (GetDcInfo /
    //GetAcInfo). Only AC L1 is verified (captured), so single phase systems only.
    RequestResult RequestDcInfo();
    RequestResult RequestAcInfo();

    //Time (millis) of the last frame from another master on the bus (e.g. a GX device,
    //header 8F F7): neither the Multiplus (83 83) nor this library (98 F7). 0 = never.
    //The time base is the one of the library: use IsForeignMasterActive() for the age.
    uint32_t GetLastForeignMasterMs();
    //True if another master was heard within the last maxAgeMs.
    bool IsForeignMasterActive(uint32_t maxAgeMs = 10000);

    //Frequency in Hz of the AC the device currently follows or generates, decoded from
    //its 0xE4 broadcast. 0 if no frame arrived within the last maxAgeMs.
    float GetAcFrequency(uint32_t maxAgeMs = 2000);

    //--- VE.Bus control lines (RJ45 pin 6 standby, pin 7 panel detect) ---
    //Optional. The lines may only be left open or pulled to VE.Bus GND.
    //Never connect a GPIO directly: drive a MOSFET (open drain to VE.Bus GND)
    //or an optocoupler (required with an isolated RS485 transceiver).
    //activeHigh = true: GPIO HIGH pulls the line to GND (MOSFET/optocoupler LED).
    //The line is set inactive (open) when the pin is assigned.
    //
    //Panel detect active: the device assumes a remote panel is connected and
    //does not switch on with its front switch until it receives a switch
    //command (SetSwitch(ChargerInverter) or SetSwitch(ChargerOnly)).
    //Standby active: enables the power of the device while panel detect is active.
    void SetPanelDetectPin(int8_t pin, bool activeHigh = true);
    void SetStandbyPin(int8_t pin, bool activeHigh = true);
    void SetPanelDetect(bool active);
    void SetStandby(bool active);
    bool GetPanelDetect();
    bool GetStandby();

    RAMVarInfo GetRamVarInfo(RamVariables variable);
    RAMVarInfo GetRamVarInfo(uint8_t address);
    SettingInfo GetSettingInfo(Settings setting);

    bool NewMasterMultiLedAvailable();
    MasterMultiLed GetMasterMultiLed();

    bool NewMultiPlusStatusAvailable();
    MultiPlusStatus GetMultiPlusStatus();

    bool NewDcInfoAvailable();
    DcInfo GetDcInfo();

    uint8_t NewAcInfoAvailable();
    AcInfo GetAcInfo(uint8_t type);

    //Get VE.BUS Version
    RequestResult ReadSoftwareVersion();
    RequestResult ReadDeviceState();
    //Force a charger state (command 0x0E). Documented in the MK2 protocol, NOT verified
    //on a device. Equalise applies a raised voltage - never use it with lithium batteries.
    //The callback reports the state like ReadDeviceState().
    //ForceToEqualise is rejected (OutsideUpperRange) unless allowEqualise is true.
    RequestResult ForceDeviceState(VEBusDefinition::CommandDeviceState command, bool allowEqualise = false);
    //VE.Bus serial number (Winmon 0x3B, not in the MK2 document). The answer is also
    //decoded when another master (GX device) asks, so it works in listen-only mode.
    RequestResult ReadSerialNumber();
    //Serial number as ASCII, "" until an answer was seen; returns the length
    size_t GetSerialNumber(char* buffer, size_t size);

    void DestuffingFAtoFF(std::vector<uint8_t>& buffer);

    //Number of received frames dropped because of a wrong checksum
    uint32_t GetChecksumErrorCount();

    //Collision detection after sending (needs the RS485 mode, i.e. a rePin).
    //Only enable it if the receiver of the RS485 IC is always enabled
    //(/RE tied to GND) so the ESP32 hears its own transmission, e.g. ADM2587E
    //with DE on the rePin and /RE on GND. If /RE is switched with DE
    //(MAX485 module, LilyGo T-CAN485) every frame would be seen as collision.
    //On a collision the frame is sent again after the next sync frame.
    void SetCollisionDetection(bool enable);
    uint32_t GetCollisionCount();

    //Listen-only mode: the library never transmits. Requests are rejected with
    //RequestError::ListenOnly (SetSwitch() is dropped), queued requests are not
    //sent, control lines are not activated. For a passive sniffer next to a GX
    //device or another master on the same VE.Bus. Can be switched at runtime.
    void SetListenOnly(bool enable);
    bool GetListenOnly();

    //Pause sending, e.g. before a firmware update or a restart. Returns after a
    //frame that is being sent has left the UART. Unlike listen-only mode, requests
    //are still accepted while paused. When transmitting is enabled again, reads and
    //switch commands (SetSwitch(), SetInputCurrentLimit(): the newest one) are sent;
    //other writes that waited are dropped and fail with Timeout (their values may be
    //outdated). Receiving continues. Default: enabled.
    void SetTransmitEnabled(bool enable);
    bool GetTransmitEnabled();

    //true if a sync frame of the device arrived within the last maxAgeMs
    //(the device sends one every 20 ms). false: not connected or device off.
    bool IsBusActive(uint32_t maxAgeMs = 1000);

    //Number of received frames dropped because the receive callback did not keep
    //up (more than ReceiveListMax frames between two Maintain() calls). Always 0
    //without a receive callback.
    uint32_t GetReceiveDroppedCount();
    static const size_t ReceiveListMax = 32;

    //--- Assistant RAM (e.g. ESS) ---
    //The address of an assistant is not fixed. It depends on the installed
    //assistants and their order. If the assistant ID is not yet known, the
    //assistant RAM records are scanned automatically (incremental, only until
    //the ID is found). The request is sent afterwards with the returned id.
    //The result is reported by the response callback (success/error).

    //Read AssistantRAM<index> of the assistant (raw 16 bit value)
    RequestResult ReadAssistantRam(uint16_t assistantId, uint8_t index);
    //Write AssistantRAM<index> of the assistant (raw 16 bit value)
    RequestResult WriteAssistantRam(uint16_t assistantId, uint8_t index, int16_t rawValue, bool eeprom = false);
    //Read count (1..6) consecutive words of one record in one request (same moment);
    //the values are in ResponseData::values[0..count-1].
    RequestResult ReadAssistantRamBlock(uint16_t assistantId, uint8_t index, uint8_t count, uint8_t instance = 0);
    //Checked write, RAM only (never EEPROM): the record header is read again right
    //before the write, independent of SetAssistantValidateInterval(). expectedSize != 0:
    //the record must have exactly this many words, else AssistantChanged.
    RequestResult WriteAssistantRamChecked(uint16_t assistantId, uint8_t index, int16_t rawValue,
        uint8_t expectedSize = 0, uint8_t instance = 0, bool onlyWithoutOtherMaster = false);
    //Change single bits of a word in one request (checked, RAM only): the word is read,
    //(word & ~mask) | (bits & mask) is written. Requests for the same word run one
    //after another. One callback, valueUint32 = word written.
    RequestResult WriteAssistantRamBits(uint16_t assistantId, uint8_t index, uint16_t mask, uint16_t bits,
        uint8_t expectedSize = 0, uint8_t instance = 0, bool onlyWithoutOtherMaster = false);
    //onlyWithoutOtherMaster: fail with WriteConflict if another master (GX) was heard
    //within the last 10 s when the write is about to be sent.
    //Assistant writes fail with WriteConflict if another master (GX) wrote the same RAM
    //ID within windowMs. 0 = off, default 60 s.
    void SetAssistantConflictWindow(uint32_t windowMs);

    //Scan all assistant records (from RAM ID 128 to the end of the list). One callback,
    //valueUint32 = number of records, then see GetAssistants().
    RequestResult ScanAssistants();
    //Copy of the instance-th record with this ID. false if not (yet) found.
    bool GetAssistant(uint16_t assistantId, AssistantRecord& record, uint8_t instance = 0);
    //Name of the assistant IDs identified on a device or in the documentation, else nullptr
    static const char* AssistantName(uint16_t assistantId);
    //Counts the detected device restarts (sync loss > 1 s, start frame,
    //LED test, assistant upload).
    //Other reasons to discard the assistant list are not counted.
    uint32_t GetDeviceRestartCount();

    //ESS assistant: AC-in setpoint in watts (AssistantRAM0).
    //Negative = import from the grid (charge), positive = feed-in (discharge) - reversed
    //compared to the GX grid setpoint. Not tested on a device yet: check it with a small value.
    RequestResult SetEssSetpoint(int16_t watts);

    //Check the assistant header before writing:
    //-1 = never, 0 = before every write (default), >0 = if the last check is older than intervalMs
    void SetAssistantValidateInterval(int32_t intervalMs);
    int32_t GetAssistantValidateInterval();

    //Discard the assistant list. It is rebuilt on the next assistant request.
    //Done automatically after a sync loss > 1 s, the start frame or LED test of a
    //restarting device, an assistant upload (0x58..0x5F), a changed header seen from another
    //master and after an error response. Assistant requests that are queued or wait
    //for their answer fail with AssistantChanged.
    void InvalidateAssistants();
    std::vector<AssistantRecord> GetAssistants();
    bool IsAssistantListComplete();

    //--- Assistant RAM observed from another master (e.g. a GX device) ---
    //Passive: decoded from the requests of the other master and the answers of the
    //device, so it also works in listen-only mode and without a connected DE/RE.
    //Only what the other master reads or writes is seen. The values are discarded
    //after a sync loss > 1 s (device restart).

    //Last value of RAM ID ramId (>= 128). Returns false if it was never seen.
    //ageMs: time since the value was seen
    bool GetObservedRam(uint8_t ramId, uint16_t& raw, uint32_t& ageMs);
    //Assistant records rebuilt from the observed ID_Size words, starting at RAM ID
    //128. complete (optional) is set if the end of the list was observed too.
    std::vector<AssistantRecord> GetObservedAssistants(bool* complete = nullptr);

private:
    enum DataOrigin : uint8_t
    {
        Normal,
        AssistantScan,      //Read of an ID_Size word during the scan
        AssistantValidate,  //Read of an ID_Size word before a write
        AssistantRead,
        AssistantWrite
    };

    struct AssistantRequest
    {
        uint8_t id = 0;              //reserved message id
        uint16_t assistantId = 0;
        uint8_t index = 0;
        bool write = false;
        int16_t value = 0;
        bool eeprom = false;
        bool validated = false;      //header checked for this request
        bool retried = false;        //read: already rescanned once after an error
        bool scanOnly = false;       //ScanAssistants()
        bool checked = false;        //write: always read the header first
        uint8_t instance = 0;
        uint8_t count = 1;           //read: number of words
        uint8_t expectedSize = 0;    //0 = any
        uint16_t mask = 0;           //!= 0: read-modify-write of these bits
        uint16_t bits = 0;
        bool onlyAlone = false;      //write: not while another master is heard
        uint32_t queuedMs = 0;
    };

    struct Data
    {
        DataOrigin origin = DataOrigin::Normal;
        AssistantRequest assistant;
        bool responseExpected;
        bool IsSent = false;
        bool IsLogged = false;
        uint8_t id = 0;
        uint8_t command;
        uint8_t address;
        uint8_t expectedResponseCode = 0;
        uint8_t addressCount = 0;                    //ReadRAMVar: number of addresses
        uint8_t addresses[MaxReadRamVariables]{};    //ReadRAMVar: requested addresses
        uint32_t sentTimeMs;
        uint32_t resendCount = 0;
        std::vector<uint8_t> requestData;
        std::vector<uint8_t> responseData;
    };

    VebusUart _serial;
    VebusLogger _log;
    TaskHandle_t _taskHandle = NULL;
    std::atomic<bool> _taskShouldExit{false};
    std::atomic<bool> _taskRunning{false};
    int _uartNum = 1;
    bool _collisionDetection = false;
    uint32_t _collisionCount = 0;
    std::atomic<bool> _listenOnly{false};
    std::atomic<bool> _transmitEnabled{true};
    void dropPendingWrites();
    std::atomic<uint32_t> _lastForeignMasterMs{0};
    //Open request on the bus that is not in the FIFO (communication task only):
    //any request of another master and our own info requests (0x21)
    enum class OpenRequest : uint8_t { None, Winmon, Info, Snapshot };
    OpenRequest _openRequest = OpenRequest::None;
    uint8_t _openRequestId = 0;      //Winmon only
    uint32_t _openRequestMs = 0;
    void setOpenRequest(OpenRequest type, uint8_t id = 0);
    void observeOpenRequest(const std::vector<uint8_t>& buffer);
    bool answerPending();
    //Set by the communication task when it sees a device restart or an upload
    std::atomic<bool> _assistantReset{false};
    bool _ledTestSeen = false;       //communication task only
    uint32_t _receiveDroppedCount = 0;

    SemaphoreHandle_t _semaphoreAssistant;  //recursive
    VEBusAssistantList _assistantList;
    std::vector<AssistantRequest> _assistantPending;
    std::vector<uint8_t> _assistantValidating;  //headers with a check in progress
    bool _assistantScanRunning = false;
    int32_t _assistantValidateIntervalMs = 0;
    volatile uint32_t _lastSyncMs = 0;
    bool _assistantSyncLost = false;
    SemaphoreHandle_t _semaphoreDataFifo;
    SemaphoreHandle_t _semaphoreStatus;
    static const size_t SerialNumberMax = 24;
    char _serialNumber[SerialNumberMax] = {};
    SemaphoreHandle_t _semaphoreReceiveData;
    int8_t _rxPin, _txPin, _rePin;

    struct ControlLine
    {
        int8_t pin = -1;
        bool activeHigh = true;
        bool active = false;
    };
    ControlLine _panelDetect;
    ControlLine _standby;
    void setupControlLine(ControlLine& line, int8_t pin, bool activeHigh);
    void writeControlLine(ControlLine& line, bool active);
    uint8_t _id = 0x7F;  //first getNextFreeId_1() increment yields 0x80
    std::vector<Data> _dataFifo;
    //Runs on core VEBUS_TASK_CORE. not thread save.
    std::vector<uint8_t> _receiveBuffer;
    uint8_t _rxChunk[VEBUS_UART_RX_BUFFER];
    std::vector<std::vector<uint8_t>> _receiveBufferList;
    Blacklist _blacklist[20];
    size_t _blacklistSize = 0;
    Whitelist _whitelist[20];
    size_t _whitelistSize = 0;
    std::vector<AcInfo> _acInfo;
    //Bit per phase: report the next info frame even if unchanged (after a sync loss)
    uint16_t _acInfoReport = 0;
    //value-initialized: a VEBus created with new (ESPHome) has no zeroed memory
    DcInfo _dcInfo{};

    //First frame of each type (also after a sync loss) is always reported, later ones only on a change.
    //Value-initialized: after a warm restart (OTA, reboot) the RAM still holds the
    //values of the last run, a VEBus created with new would see "no change".
    bool _dcInfoReceived = false;
    bool _masterMultiLedReceived = false;
    bool _chargerConditionReceived = false;
    bool _batteryConditionReceived = false;

    MasterMultiLed _masterMultiLed{};
    volatile bool _masterMultiLedNewData = false;
    volatile bool _masterMultiLedLogged = false;

    MultiPlusStatus _multiPlusStatus{};
    volatile bool _multiPlusStatusNewData = false;
    volatile bool _multiPlusStatusLogged = false;

    LogLevel _logLevel = LogLevel::None;

    std::function<void(ResponseData&)> _onResponseCb;
    std::function<void(std::vector<uint8_t>&)> _onReceiveCb;
    //without a receive callback the communication task does not copy any frame
    std::atomic<bool> _receiveCbSet{false};

    std::atomic<bool> _communitationIsRunning{false};
    std::atomic<bool> _communitationIsResumed{false};
    uint32_t _checksumErrorCount = 0;


    //Failed requests detected in the communication task, reported by Maintain()
    //(protected by _semaphoreDataFifo)
    std::vector<std::pair<Data, RequestError>> _failedNotifications;
    //WaitForResult() state (maintenance context only)
    uint8_t _waitId = 0;
    bool _waitDone = false;
    ResponseData _waitResult;

    void dispatchResponse(ResponseData& responseData);
    void notifyFailed(Data& data, RequestError error);
    void drainFailedNotifications();
    //request with an answer: fills in the fields and assigns a free id (false: none free)
    bool prepareRequest(Data& data, uint8_t command, uint8_t address, uint8_t expectedResponseCode);
    //moves the data into the FIFO
    RequestResult queueRequest(Data& data, bool updateIfExist = true);
    //command WriteRAMVar or WriteSetting
    RequestResult queueWriteViaID(uint8_t command, uint8_t address, uint16_t rawValue, bool eeprom);
    //queues a frame without response (DVCC frames); same command+address replaces a pending one
    RequestResult queueBroadcast(uint8_t command, uint8_t address, const std::vector<uint8_t>& frame);

    void addOrUpdateFifo(Data&& data, bool updateIfExist = true);
    static bool replaces(const Data& data, const Data& pending);
    bool getNextFreeId_1(uint8_t& id);

    ReceivedMessageType decodeVEbusFrame(std::vector<uint8_t>& buffer);
    void decodeChargerInverterCondition(std::vector<uint8_t>& buffer); //0x80
    void decodeBatteryCondition(std::vector<uint8_t>& buffer); //0x70
    static bool isBatteryConditionFrame(const std::vector<uint8_t>& buffer);
    void decodeMasterMultiLed(std::vector<uint8_t>& buffer); //0x41
    void decodeInfoFrame(std::vector<uint8_t>& buffer); // 0x20
    void decodeSerialNumber(std::vector<uint8_t>& buffer); // 0x00 .. 0x9D

    //Passive observer of the assistant RAM accesses of another master
    struct ObservedRequest
    {
        bool used = false;
        uint8_t id = 0;
        uint8_t command = 0;
        uint8_t count = 0;                           //number of addresses
        uint8_t addresses[MaxReadRamVariables]{};
        uint16_t value = 0;                          //WriteViaID: written value
        uint32_t timeMs = 0;
    };
    static const size_t ObservedRequestMax = 8;      //a GX uses the ids E4..E7
    static const size_t ObservedRamSize = 128;       //RAM ID 128..255
    //time another master wrote the word, 0 = never
    uint32_t _foreignWriteMs[ObservedRamSize]{};
    void storeForeignWrite(uint8_t ramId);
    bool foreignWriteRecent(uint8_t ramId);
    bool writeBlocked(const AssistantRequest& request, uint8_t address);
    bool assistantBitsBusy(uint8_t address);
    uint32_t _conflictWindowMs = 60000;
    uint32_t _deviceRestartCount = 0;
    std::atomic<uint16_t> _acPeriod{0};
    std::atomic<uint32_t> _acPeriodMs{0};
    ObservedRequest _observedRequests[ObservedRequestMax];
    uint16_t _observedRam[ObservedRamSize]{};
    uint32_t _observedRamMs[ObservedRamSize]{};      //0 = never seen
    void observeRequest(const std::vector<uint8_t>& buffer);
    void observeAnswer(const std::vector<uint8_t>& buffer);
    void storeObservedRam(uint8_t ramId, uint16_t raw);
    void clearObservedRam();

    void saveSettingInfoData(Data& data);
    void saveRamVarInfoData(Data& data);
    //Receiving and answering, runs in the communication task
    void commandHandling();
    ReceivedMessageType handleFrame(std::vector<uint8_t>& frame);
    void storeReceivedFrame(const std::vector<uint8_t>& frame);
    void handleSync(uint8_t frameNr, bool inTime);
    void sendNextRequest(uint8_t frameNr);

    bool sendData(VEBus::Data& data, uint8_t& frameNr);
    void checkResponseMessage();
    void saveResponseData(Data& data);
    void convertRamValue(uint8_t address, uint8_t lo, uint8_t hi, RamValue& value);

    RequestResult addAssistantRequest(AssistantRequest& request);
    void processAssistantPending();
    void queueAssistantScanStep();
    void queueAssistantValidate(const AssistantRecord& record);
    void queueAssistantAccess(const AssistantRequest& request, uint8_t address);
    AssistantRecord* findAssistantRecord(uint16_t assistantId, uint8_t header);
    void setAssistantValidated(AssistantRecord& record);
    void endAssistantValidate(uint8_t header);
    bool assistantValidationDue(const AssistantRecord& record);
    void handleAssistantResponse(Data& data);
    void handleAssistantFailure(Data& data, RequestError error);
    void failAssistantRequest(const AssistantRequest& request, RequestError error, uint8_t responseCode = 0);
    void failPendingAssistantRequest(size_t index, RequestError error);
    //Results decided without an answer of the device. They can be found while the
    //request function still runs, so they are reported by the next Maintain():
    //the caller knows the id then (protected by _semaphoreAssistant).
    std::vector<ResponseData> _assistantResults;
    void drainAssistantResults();
    void invalidateAssistantsLocked();
    void checkAssistantSync();
    void resetReceivedFlags();
    void dropAssistantMessages();
    void onDeviceRestart();
    void handleAssistantReset();
    void checkAssistantPendingTimeout();
    void garbageCollector();
    void logging();
};
#endif

