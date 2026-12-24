// VEBusDataConverter.cpp - raw value <-> physical value conversion
#include "VEBusDataConverter.h"
#include <cstdlib>
#include <cmath>
#include <cstdint>

//Formulas of the MK2 protocol (chapters 7.3.8 and 7.3.9):
//  value = scale * (raw + offset)
//RAM variables: scale = abs(Sc), from 0x4000 on 1 / (0x8000 - abs(Sc)); raw is signed if Sc < 0.
//Offset 0x8000 marks a single bit, Sc is then the bit number + 1.
//Settings: scale = Sc if Sc > 0, else 1 / -Sc; raw is unsigned.
namespace
{
	const int16_t BIT_VARIABLE_OFFSET = INT16_MIN;	//0x8000

	//value = steps * numerator / divisor (keeps 1/100 etc. exact)
	struct Factor
	{
		float numerator;
		float divisor;
	};

	Factor ramFactor(int16_t sc)
	{
		int32_t scale = abs((int32_t)sc);
		if (scale >= 0x4000) return { 1.0f, (float)(0x8000 - scale) };
		return { (float)scale, 1.0f };
	}

	Factor settingFactor(int16_t sc)
	{
		if (sc > 0) return { (float)sc, 1.0f };
		return { 1.0f, (float)(-(int32_t)sc) };
	}

	//nearest raw step (truncating would turn e.g. 13.31 V into raw 1330), limited to [low, high]
	int32_t toRaw(float value, Factor factor, int16_t offset, int32_t low, int32_t high)
	{
		if (factor.numerator == 0.0f || factor.divisor == 0.0f) return 0;
		float raw = value * factor.divisor / factor.numerator - (float)offset;
		if (raw < (float)low) return low;
		if (raw > (float)high) return high;
		return (int32_t)lroundf(raw);
	}

	float toValue(int32_t raw, Factor factor, int16_t offset)
	{
		if (factor.divisor == 0.0f) return 0.0f;
		return (float)(raw + offset) * factor.numerator / factor.divisor;
	}
}

uint16_t VEBusDataConverter::convertRamVarToRawValue(RamVariables variable, float value)
{
	const RAMVarInfo& info = _ramVarInfoList[variable];
	return (uint16_t)toRaw(value, ramFactor(info.Scale), info.Offset, 0, UINT16_MAX);
}

float VEBusDataConverter::convertRamVarToValue(RamVariables variable, uint16_t rawValue)
{
	const RAMVarInfo& info = _ramVarInfoList[variable];
	if (info.Offset == BIT_VARIABLE_OFFSET)
	{
		int bit = abs((int32_t)info.Scale) - 1;
		return (bit >= 0 && bit < 16) ? (float)((rawValue >> bit) & 1) : 0.0f;
	}
	return toValue(rawValue, ramFactor(info.Scale), info.Offset);
}

int16_t VEBusDataConverter::convertRamVarToRawValueSigned(RamVariables variable, float value)
{
	const RAMVarInfo& info = _ramVarInfoList[variable];
	return (int16_t)toRaw(value, ramFactor(info.Scale), info.Offset, INT16_MIN, INT16_MAX);
}

float VEBusDataConverter::convertRamVarToValueSigned(RamVariables variable, int16_t rawValue)
{
	const RAMVarInfo& info = _ramVarInfoList[variable];
	if (info.Offset == BIT_VARIABLE_OFFSET) return convertRamVarToValue(variable, (uint16_t)rawValue);
	return toValue(rawValue, ramFactor(info.Scale), info.Offset);
}

uint16_t VEBusDataConverter::convertSettingToRawValue(Settings setting, float value)
{
	const SettingInfo& info = _settingInfoList[setting];
	return (uint16_t)toRaw(value, settingFactor(info.Scale), info.Offset, 0, UINT16_MAX);
}

float VEBusDataConverter::convertSettingToValue(Settings setting, uint16_t rawValue)
{
	const SettingInfo& info = _settingInfoList[setting];
	return toValue(rawValue, settingFactor(info.Scale), info.Offset);
}
