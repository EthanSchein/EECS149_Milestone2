#pragma once
#include <stdint.h>
#define COMMANDER_PRIORITY_DISABLE 0
#define COMMANDER_PRIORITY_HIGHLEVEL 1
#define COMMANDER_PRIORITY_CRTP 2
uint32_t commanderGetInactivityTime(void);
int commanderGetActivePriority(void);
void commanderRelaxPriority(void);
