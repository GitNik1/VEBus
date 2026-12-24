// VEBusMessageBuilder.cpp - frame building, (de)stuffing and checksums
#include "VEBusMessageBuilder.h"
#include <initializer_list>

namespace
{
	uint8_t lo(uint32_t value) { return value & 0xFF; }
	uint8_t hi(uint32_t value) { return (value >> 8) & 0xFF; }

	//Winmon request: 00 <id> <command> <arguments>
	void winmonRequest(std::vector<uint8_t>& buffer, uint8_t id, uint8_t command, std::initializer_list<uint8_t> arguments)
	{
		buffer.reserve(10);   //longest request: 3 + 6 RAM IDs
		buffer.assign({ 0x00, id, command });
		buffer.insert(buffer.end(), arguments);
	}
}

void VEBusMessageBuilder::destuffingFAtoFF(std::vector<uint8_t>& buffer)
{
	for (size_t i = 4; i < buffer.size(); i++)
	{
		//A checksum of 0xFA is sent unescaped, directly followed by the End Of Frame
		if (buffer[i] == 0xFA && i + 2 < buffer.size())
		{
			buffer[i] = buffer[i + 1] + 0x80;
			buffer.erase(buffer.begin() + i + 1);
		}
	}
}

void VEBusMessageBuilder::prepareCommand(std::vector<uint8_t>& buffer, uint8_t frameNr)
{
	buffer.insert(buffer.begin(), { MK3_ID_0, MK3_ID_1, DATA_FRAME, (uint8_t)NEXT_FRAME_NR(frameNr) });
}

void VEBusMessageBuilder::prepareCommandWriteViaID(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint8_t address, uint16_t value, StorageType storageType)
{
	const uint8_t type = (winmonCommand == WinmonCommand::WriteRAMVar) ? VariableType::RamVar : VariableType::Setting;
	const uint8_t flags = type | (uint8_t)storageType;   // 0x02 -> no eeprom write
	winmonRequest(buffer, id, WinmonCommand::WriteViaID, { flags, address, lo(value), hi(value) });
}

// * address size up to 6
// Response: 0x85 / 0x90 < Lo(Value) > < Hi(Value)>  
// 0x85 = RamReadOK. 
// 0x90 = Variable not supported(in which case <Value> is not valid).
void VEBusMessageBuilder::prepareCommandReadMultiRAMVar(std::vector<uint8_t>& buffer, uint8_t id, const uint8_t* addresses, uint8_t addressSize)
{
	winmonRequest(buffer, id, WinmonCommand::ReadRAMVar, {});
	buffer.insert(buffer.end(), addresses, addresses + addressSize);
}

void VEBusMessageBuilder::prepareCommandReadSetting(std::vector<uint8_t>& buffer, uint8_t id, uint16_t address)
{
	winmonRequest(buffer, id, WinmonCommand::ReadSetting, { lo(address), hi(address) });
}

// This command must be followed by writeData (CommandWriteData). 
// Response: None
void VEBusMessageBuilder::prepareCommandWriteAddress(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint16_t address)
{
	winmonRequest(buffer, id, winmonCommand, { lo(address), hi(address) });
}

// This command must be after writeAddress (CommandWriteSetting or CommandWriteRAMVar).
// Response:  0x87 / 0x88 XX XX  
// 0x87 = successful RAM write. 
// 0x88 = successful setting write.
void VEBusMessageBuilder::prepareCommandWriteData(std::vector<uint8_t>& buffer, uint8_t id, uint16_t value)
{
	winmonRequest(buffer, id, WinmonCommand::WriteData, { lo(value), hi(value) });
}

void VEBusMessageBuilder::prepareCommandReadInfo(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand, uint16_t setting)
{
	winmonRequest(buffer, id, winmonCommand, { lo(setting), hi(setting) });
}

//long Winmon frames
void VEBusMessageBuilder::prepareCommandReadSoftwareVersion(std::vector<uint8_t>& buffer, uint8_t id, uint8_t winmonCommand)
{
	winmonRequest(buffer, id, winmonCommand, {});
}

void VEBusMessageBuilder::prepareCommandSetGetDeviceState(std::vector<uint8_t>& buffer, uint8_t id, CommandDeviceState command, uint8_t state)
{
	winmonRequest(buffer, id, WinmonCommand::GetSetDeviceState, { (uint8_t)command, state });
}

//prepareCommand without ID
void VEBusMessageBuilder::prepareCommandSetSwitchState(std::vector<uint8_t>& buffer, SwitchState switchState)
{
	buffer.assign({ 0x3F, switchState, 0x00, 0x00, 0x00 });
}

//Same frame as a GX device sends to set the AC input current limit (captured from a
//Cerbo GX): 3F C0 71 <limit lo hi, 0.1 A>. The meaning of
//C0/71 is not documented, the bytes are sent exactly as the GX does.
void VEBusMessageBuilder::prepareCommandSetInputCurrentLimit(std::vector<uint8_t>& buffer, uint16_t limitDeciAmps)
{
	buffer.assign({ 0x3F, 0xC0, 0x71, lo(limitDeciAmps), hi(limitDeciAmps) });
}

//GX -> Multiplus: battery voltage from the BMS, 3D 10 <0.01 V lo hi> 00
void VEBusMessageBuilder::prepareCommandBatteryVoltage(std::vector<uint8_t>& buffer, uint16_t centiVolts)
{
	buffer.assign({ 0x3D, 0x10, lo(centiVolts), hi(centiVolts), 0x00 });
}

//GX -> Multiplus: DVCC limits, 3D 0F <CVL 0.01 V, 2 bytes> <CCL 0.1 A, 3 bytes>
//<DVL 0.01 V, 2 bytes> <DCL 0.1 A, 3 bytes> (captured: 8C 05 96 00 00 10 04 70 17 00)
void VEBusMessageBuilder::prepareCommandDvccLimits(std::vector<uint8_t>& buffer, uint16_t cvlCentiVolts, uint32_t cclDeciAmps,
	uint16_t dvlCentiVolts, uint32_t dclDeciAmps)
{
	buffer.assign({ 0x3D, 0x0F,
		lo(cvlCentiVolts), hi(cvlCentiVolts), lo(cclDeciAmps), hi(cclDeciAmps), lo(cclDeciAmps >> 16),
		lo(dvlCentiVolts), hi(dvlCentiVolts), lo(dclDeciAmps), hi(dclDeciAmps), lo(dclDeciAmps >> 16) });
}

//Info request, captured from a GX: 21 00 00 00 00 08 <selector>
//selector FF = DC info ('F' 0), 00 = AC L1 info ('F' 1); the device answers with an
//info frame 0x20. Without such requests a Multiplus sends no info frames.
void VEBusMessageBuilder::prepareCommandInfoRequest(std::vector<uint8_t>& buffer, uint8_t selector)
{
	buffer.assign({ 0x21, 0x00, 0x00, 0x00, 0x00, 0x08, selector });
}

//GX -> Multiplus: state of charge from the BMS, 38 04 <0.5 % lo hi> 00
void VEBusMessageBuilder::prepareCommandStateOfCharge(std::vector<uint8_t>& buffer, uint16_t halfPercent)
{
	buffer.assign({ 0x38, 0x04, lo(halfPercent), hi(halfPercent), 0x00 });
}

void VEBusMessageBuilder::stuffingFAtoFF(std::vector<uint8_t>& buffer)
{
	//size_t: a uint8_t index would wrap (endless loop) on buffers >= 256 bytes
	for (size_t i = 4; i < buffer.size(); i++)
	{
		if (buffer[i] >= 0xFA)
		{
			buffer[i] = 0x70 | (buffer[i] & 0x0F);
			buffer.insert(buffer.begin() + i, 0xFA);
		}
	}
}

//Sum of all bytes from index 2 up to and including the checksum and
//the End Of Frame byte must be 0. In sync frames byte 4 (0x55) is not
//part of the checksum.
//Example sync: 83 83 FD 02 55 51 18 02 97 FF
//Example data: 83 83 FE 3C 00 E6 87 5A FF
bool VEBusMessageBuilder::checksumIsValid(const std::vector<uint8_t>& buffer)
{
	if (buffer.size() < 5) return false;

	uint8_t sum = 0;
	for (size_t i = 2; i < buffer.size(); i++)
	{
		if ((i == 4) && (buffer[2] == SYNC_FRAME)) continue;
		sum += buffer[i];
	}
	return sum == 0;
}

void VEBusMessageBuilder::appendChecksum(std::vector<uint8_t>& buffer)
{
	//calculate checksum without MK3_ID
	uint8_t cs = 1;
	if (buffer.size() < 2) return;

	for (size_t i = 2; i < buffer.size(); i++) cs -= buffer[i];

	if (cs >= 0xFB)
	{
		buffer.push_back(0xFA);
		buffer.push_back(cs - 0xFA);
	}
	else
	{
		buffer.push_back(cs);
	}

	buffer.push_back(END_OF_FRAME);  //End Of Frame
}
