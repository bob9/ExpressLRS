#pragma once

#include "device.h"

void checkBackpackUpdate();
void sendCRSFTelemetryToBackpack(uint8_t *data);
void sendMAVLinkTelemetryToBackpack(uint8_t *data);
// send the handset date/time to the backpack to set its RTC
// timeData is 6 bytes: year-1900, month 0-11, day, hour, minute, second
void sendTimeToBackpack(const uint8_t *timeData);

extern bool HTEnableFlagReadyToSend;
extern bool BackpackTelemReadyToSend;

extern device_t Backpack_device;
