// VEBusDataConverter.h
//
// Converts raw 16 bit values of RAM variables and settings into physical
// values (and back) using the scale/offset tables. The tables start with the
// defaults of the Multiplus-II 12/3000 and are updated by ReadInfo().

#ifndef _VEBUSDATACONVERTER_h
#define _VEBUSDATACONVERTER_h

#include <cstdint>
#include "VEBusDefinition.h"

using namespace VEBusDefinition;

class VEBusDataConverter
{
protected:
    SettingInfo _settingInfoList[Settings::SizeOfSettingsStruct] = { DefaultSettingInfoList };
    RAMVarInfo _ramVarInfoList[RamVariables::SizeOfRamVarStruct] = { DefaultRamVarInfoList };

    uint16_t convertRamVarToRawValue(RamVariables variable, float value);
    float convertRamVarToValue(RamVariables variable, uint16_t rawValue);

    int16_t convertRamVarToRawValueSigned(RamVariables variable, float value);
    float convertRamVarToValueSigned(RamVariables variable, int16_t rawValue);

    uint16_t convertSettingToRawValue(Settings setting, float value);
    float convertSettingToValue(Settings setting, uint16_t rawValue);
};

#endif
