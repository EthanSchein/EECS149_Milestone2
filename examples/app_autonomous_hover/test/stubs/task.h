/* Host stub (test_flight.c): time is the test's clock; a delay lets the
 * test run the other tasks' work meanwhile. */
#pragma once
#include "FreeRTOS.h"

TickType_t xTaskGetTickCount(void);
uint32_t ulTaskNotifyTake(BaseType_t clearOnExit, TickType_t ticksToWait);
void xTaskNotifyGive(TaskHandle_t task);
void vTaskDelay(TickType_t ticks);
#define taskENTER_CRITICAL() do { } while (0)
#define taskEXIT_CRITICAL() do { } while (0)
