/* Host stub of the firmware's parameter API (param_logic.h). */
#pragma once
#include <stdint.h>
typedef struct paramVarId_s {
  uint16_t id;
  uint16_t index;
} __attribute__((packed)) paramVarId_t;
#define PARAM_VARID_IS_VALID(varId) (varId.id != 0xffffu)
paramVarId_t paramGetVarId(const char* group, const char* name);
unsigned int paramGetUint(paramVarId_t varid);
void paramSetInt(paramVarId_t varid, int valuei);
void paramSetFloat(paramVarId_t varid, float valuef);
