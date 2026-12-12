/* Host stub: console text goes to the test (kept, printed with -v). */
#pragma once
void stubDebugPrint(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
#define DEBUG_PRINT(fmt, ...) stubDebugPrint(fmt, ##__VA_ARGS__)
