/* Hardware abstraction layer. The board support package implements these with the STM32 HAL/LL. */
#ifndef HAL_H
#define HAL_H
#include <stdint.h>
#include "mc.h"

typedef struct {
    real_t q[4];     /* attitude from star tracker / AHRS, scalar-last, unit norm */
    real_t w[3];     /* gyro rates [rad/s] */
    int valid;       /* CRC / range / freshness checks passed */
} SensorSample;

void     hal_init(void);                          /* clocks, GPIO, SPI/UART+DMA, DWT, IWDG */
int      hal_read_sensors(SensorSample *out);     /* blocks on the DMA-complete notification, <= 5 ms timeout; 1 = ok */
int      hal_read_wheel_speeds(real_t omega[4]);  /* tachometers [rad/s]; 1 = ok */
void     hal_write_wheel_torque(const real_t tq[4]);   /* N m -> DAC / CAN-FD / PWM set-points */
void     hal_watchdog_kick(void);
uint32_t hal_cycles(void);                        /* DWT->CYCCNT, for WCET + jitter measurement */
void     hal_log_fault(uint32_t code);
#endif
