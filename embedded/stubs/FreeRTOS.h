/* Minimal host stubs: ONLY for `make embedded-check` (syntax / type check of the flight sources). */
#pragma once
#include <stdint.h>
typedef uint32_t TickType_t; typedef int32_t BaseType_t; typedef uint32_t StackType_t;
typedef void* TaskHandle_t; typedef struct { uint32_t dummy[24]; } StaticTask_t;
#define configMINIMAL_STACK_SIZE 128
#define configTICK_RATE_HZ 1000
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define pdTRUE 1
