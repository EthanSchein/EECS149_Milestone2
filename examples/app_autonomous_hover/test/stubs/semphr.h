/* Host stub: one thread, nothing to lock. */
#pragma once
#include "FreeRTOS.h"
typedef void* SemaphoreHandle_t;
typedef struct { int unused; } StaticSemaphore_t;
#define xSemaphoreCreateMutexStatic(buf) ((SemaphoreHandle_t)(buf))
#define xSemaphoreTake(s, t) ((void)(s), (void)(t), pdTRUE)
#define xSemaphoreGive(s) ((void)(s), pdTRUE)
