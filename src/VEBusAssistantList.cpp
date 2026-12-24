/*
 Name:		VEBusAssistantList.cpp
 Author:	nriedle
*/

#include "VEBusAssistantList.h"

void VEBusAssistantList::Clear()
{
    _records.clear();
    _next = StartAddress;
    _complete = false;
}

VEBusAssistantList::ScanResult VEBusAssistantList::AddScanWord(uint16_t address, uint16_t word)
{
    //Late answer of an older scan (e.g. after Clear())
    if (_complete || address != _next) return Ignored;

    //0x0000 marks the end of the assistant RAM records, 0xFFFF is never a record
    if ((word == 0) || (word == 0xFFFF))
    {
        _complete = true;
        return Complete;
    }

    AssistantRecord record;
    record.id = IdFromWord(word);
    record.size = SizeFromWord(word);
    record.header = (uint8_t)address;
    _records.push_back(record);

    //Size 0 is valid, the next record follows directly
    _next = address + record.size + 1;

    //Protection against garbage: RAM IDs are 8 bit in WriteViaID / ReadRAMVar here
    if ((_next > 255) || (_records.size() >= MaxRecords))
    {
        _complete = true;
        return Complete;
    }

    return Added;
}

AssistantRecord* VEBusAssistantList::Find(uint16_t id, uint8_t instance)
{
    for (auto& record : _records)
    {
        if (record.id != id) continue;
        if (instance == 0) return &record;
        instance--;
    }
    return nullptr;
}

bool VEBusAssistantList::RamAddress(const AssistantRecord& record, uint8_t index, uint8_t& address)
{
    if (index >= record.size) return false;
    uint16_t ramId = record.header + 1 + index;
    if (ramId > 255) return false;
    address = (uint8_t)ramId;
    return true;
}

bool VEBusAssistantList::HeaderMatches(const AssistantRecord& record, uint16_t word)
{
    return (IdFromWord(word) == record.id) && (SizeFromWord(word) == record.size);
}
