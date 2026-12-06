#pragma once
#include "FreeRTOS.h"
typedef void (*TaskFunction_t)(void*);
TaskHandle_t xTaskCreateStatic(TaskFunction_t, const char*, uint32_t, void*, unsigned, StackType_t*, StaticTask_t*);
void vTaskDelayUntil(TickType_t*, TickType_t);
void vTaskDelay(TickType_t);
void vTaskStartScheduler(void);
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define taskDISABLE_INTERRUPTS() ((void)0)
