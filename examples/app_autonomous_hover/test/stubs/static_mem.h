/* Host stub: no tasks are created; the test calls the task bodies. */
#pragma once
#define NO_DMA_CCM_SAFE_ZERO_INIT
#define STATIC_MEM_TASK_ALLOC(NAME, STACK_DEPTH) extern int stubTaskAlloc_##NAME
#define STATIC_MEM_TASK_CREATE(NAME, FUNCTION, TASK_NAME, PARAMETERS, PRIORITY) ((void)(FUNCTION), (TaskHandle_t)0)
