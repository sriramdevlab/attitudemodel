/* Flight entry point (STM32F4-Discovery / any Cortex-M4F). Initialisation order is deliberate:
 *   1. clocks, peripherals, DWT cycle counter, watchdog          (hal_init)
 *   2. module init + FIRST Riccati solve, scheduler not running   (inside app_create_tasks)
 *   3. static tasks created                                       (no heap)
 *   4. scheduler started: from here on everything is driven by vTaskDelayUntil() periods. */
#include "FreeRTOS.h"
#include "task.h"
#include "hal.h"
#include "tasks.h"

void vAssertCalled(const char *file, int line) { (void)file; (void)line; taskDISABLE_INTERRUPTS(); for (;;) {} }   /* IWDG resets */
void vApplicationStackOverflowHook(TaskHandle_t t, char *name) { (void)t; (void)name; taskDISABLE_INTERRUPTS(); for (;;) {} }

/* required when configSUPPORT_STATIC_ALLOCATION == 1 */
void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack, uint32_t *size) {
    static StaticTask_t idle_tcb;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *tcb = &idle_tcb; *stack = idle_stack; *size = configMINIMAL_STACK_SIZE;
}

int main(void) {
    hal_init();                                        /* 1 */
    if (!app_create_tasks()) {                         /* 2 + 3 */
        hal_log_fault(0x80000000u);                    /* never fly with a bad gain: let the watchdog reset */
        for (;;) {}
    }
    vTaskStartScheduler();                             /* 4 (never returns) */
    for (;;) {}
}
