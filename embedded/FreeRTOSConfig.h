/* FreeRTOSConfig.h -- STM32F407 (Cortex-M4F @ 168 MHz) STM32F4-Discovery. Framework-level values. */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#define configUSE_PREEMPTION                     1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  1
#define configCPU_CLOCK_HZ                       ( 168000000UL )
#define configTICK_RATE_HZ                       ( ( TickType_t ) 1000 )   /* 1 ms tick: all task periods are integer ms */
#define configMAX_PRIORITIES                     ( 6 )
#define configMINIMAL_STACK_SIZE                 ( ( uint16_t ) 128 )      /* words */
#define configUSE_16_BIT_TICKS                   0
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_TIME_SLICING                   0   /* strict fixed priority: one task per priority level */
#define configUSE_MUTEXES                        1
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_TIMERS                         0
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0

/* memory: everything statically allocated -> no heap, no fragmentation, deterministic start-up */
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         0

/* robustness */
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_MALLOC_FAILED_HOOK             0
#define configASSERT( x )                        if( ( x ) == 0 ) { vAssertCalled( __FILE__, __LINE__ ); }
#define configGENERATE_RUN_TIME_STATS            0   /* DWT cycle counter is used directly for WCET measurement */

/* Cortex-M interrupt priorities (4 priority bits on STM32F4) */
#ifdef __NVIC_PRIO_BITS
  #define configPRIO_BITS                        __NVIC_PRIO_BITS
#else
  #define configPRIO_BITS                        4
#endif
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY      15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5   /* ISRs that call FromISR APIs must use priority >= 5 */
#define configKERNEL_INTERRUPT_PRIORITY          ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY     ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

#define INCLUDE_vTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskGetTickCount                1
#define INCLUDE_vTaskSuspend                     1

#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

void vAssertCalled( const char *file, int line );
#endif
