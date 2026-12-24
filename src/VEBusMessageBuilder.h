// VEBusMessageBuilder.h
//
// Builds VE.Bus (MK3) request frames: header, payload of the winmon commands,
// byte stuffing (0xFA..0xFF) and checksum. Pure functions, no state.

#ifndef _VEBUSMESSAGEBUILDER_h
#define _VEBUSMESSAGEBUILDER_h

#include <cstdint>
#include <cstddef>
#include <vector>
#include "VEBusDefinition.h"

using namespace VEBusDefinition;

class VEBusMessageBuilder
{
protected:
    static void prepareCommand(std::vector<uint8_t>& buffer, uint8_t frameNr);
    static void prepareCommandWriteViaID(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint8_t address, uint16_t value, StorageType storageType);
    static void prepareCommandReadMultiRAMVar(std::vector<uint8_t>& buffer, uint8_t id, const uint8_t* addresses, uint8_t addressSize);
    static void prepareCommandReadSetting(std::vector<uint8_t>& buffer, uint8_t id, uint16_t address);
    static void prepareCommandWriteAddress(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint16_t address);
    static void prepareCommandWriteData(std::vector<uint8_t>& buffer, uint8_t id, uint16_t value);
    static void prepareCommandReadInfo(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint16_t setting);
    static void prepareCommandReadSoftwareVersion(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand);
    static void prepareCommandSetGetDeviceState(std::vector<uint8_t>& buffer, uint8_t id, CommandDeviceState command, uint8_t state = 0);

    static void prepareCommandSetSwitchState(std::vector<uint8_t>& buffer, SwitchState switchState);
    static void prepareCommandSetInputCurrentLimit(std::vector<uint8_t>& buffer, uint16_t limitDeciAmps);
    //DVCC frames like a GX device sends them
    static void prepareCommandBatteryVoltage(std::vector<uint8_t>& buffer, uint16_t centiVolts);
    static void prepareCommandDvccLimits(std::vector<uint8_t>& buffer, uint16_t cvlCentiVolts, uint32_t cclDeciAmps,
                                         uint16_t dvlCentiVolts, uint32_t dclDeciAmps);
    static void prepareCommandStateOfCharge(std::vector<uint8_t>& buffer, uint16_t halfPercent);
    //Info request (MK2 'F' 0 / 1 on the wire, frame type 0x21), as a GX device sends it
    static void prepareCommandInfoRequest(std::vector<uint8_t>& buffer, uint8_t selector);

    static void stuffingFAtoFF(std::vector<uint8_t>& buffer);
    static void appendChecksum(std::vector<uint8_t>& buffer);
    static bool checksumIsValid(const std::vector<uint8_t>& buffer);


    static void destuffingFAtoFF(std::vector<uint8_t>& buffer);
};

#endif
