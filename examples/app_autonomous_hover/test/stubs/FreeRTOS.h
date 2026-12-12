/* Host stub of the FreeRTOS API the app uses (test_flight.c). 1 tick = 1 ms. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef long BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFFFFFFu
#define M2T(X) ((unsigned int)(X))
#define T2M(X) ((unsigned int)(X))
