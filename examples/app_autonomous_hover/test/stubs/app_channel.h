/* Host stub of the app channel: the test feeds packets and keeps the replies. */
#pragma once
#include <stddef.h>
#define APPCHANNEL_MTU (30)
size_t appchannelReceiveDataPacket(void* buffer, size_t max_length, int timeout_ms);
int appchannelSendDataPacket(void* data, size_t length);
