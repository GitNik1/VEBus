/*
 Name:		VEBusAssistantList.h
 Author:	nriedle

 List of the assistant RAM records of one VE.Bus device.
 Pure logic without Arduino/FreeRTOS dependencies (host testable).

 Victron "ESS mode 2 and 3", 3.6.2:
 The assistant RAM is filled from RAM ID 128 with assistant RAM records.
 Each record starts with an ID_Size word 0xZZZY followed by Y AssistantRAM words.
   ZZZ = assistant ID (HUB4 = 3, ESS = 5)
   Y   = number of AssistantRAM words that follow (can be 0)
 The position of a record depends on the installed assistants and their order,
 so the list is built by scanning.

 The scan is incremental: it is only continued while an assistant ID is
 searched that is not yet in the list.
*/

#ifndef _VEBusAssistantList_h
#define _VEBusAssistantList_h

#include <stdint.h>
#include <stddef.h>
#include <vector>

struct AssistantRecord
{
    uint16_t id = 0;              //Assistant ID (ZZZ)
    uint8_t header = 0;           //RAM ID of the ID_Size word
    uint8_t size = 0;             //Number of AssistantRAM words (Y)
    uint32_t lastValidatedMs = 0; //Last time the header was checked
    bool validated = false;       //Header was checked at least once
};

class VEBusAssistantList
{
public:
    static const uint8_t StartAddress = 128;
    static const size_t MaxRecords = 16;

    enum ScanResult
    {
        Added,      //Record added, scan can continue at NextAddress()
        Complete,   //End of the list reached
        Ignored     //Word does not belong to the expected address
    };

    void Clear();

    //Evaluate the word read from RAM ID 'address' during the scan
    ScanResult AddScanWord(uint16_t address, uint16_t word);

    bool IsComplete() const { return _complete; }
    uint8_t NextAddress() const { return (uint8_t)_next; }

    //instance 0 = first record with this ID, 1 = second one, ...
    AssistantRecord* Find(uint16_t id, uint8_t instance = 0);
    const std::vector<AssistantRecord>& Records() const { return _records; }

    //RAM ID of AssistantRAM<index>. Returns false if index >= size
    static bool RamAddress(const AssistantRecord& record, uint8_t index, uint8_t& address);

    //Check if the ID_Size word read at record.header still matches the record
    static bool HeaderMatches(const AssistantRecord& record, uint16_t word);

    static uint16_t IdFromWord(uint16_t word) { return (word & 0xFFF0) >> 4; }
    static uint8_t SizeFromWord(uint16_t word) { return word & 0x000F; }

private:
    std::vector<AssistantRecord> _records;
    uint16_t _next = StartAddress;
    bool _complete = false;
};

#endif
