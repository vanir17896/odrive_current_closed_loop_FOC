#ifndef __BRAKE_H__
#define __BRAKE_H__

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/*
 * TIM2 (Aux Half-Bridge on ODrive v3.6):
 *  - Clock: 84 MHz, Center-Aligned 3, ARR = 4096 -> f_PWM ~ 10.25 kHz
 *  - CH3 (PB10 = AUX_L): PWM2, Polarity LOW  -> ON when CNT < CCR3
 *  - CH4 (PB11 = AUX_H): PWM2, Polarity HIGH -> ON when CNT >= CCR4
 *  - Dead-time: CCR4 - CCR3 >= 40 ticks (~476 ns)
 */
#define BRAKE_ARR_TICKS                 ((uint32_t)TIM_APB1_PERIOD_CLOCKS)   /* 4096 */
#define BRAKE_DEADTIME_TICKS            ((uint32_t)TIM_APB1_DEADTIME_CLOCKS) /* 40   */
#define BRAKE_CCR3_MAX_SAFE             (BRAKE_ARR_TICKS - BRAKE_DEADTIME_TICKS) /* 4056 */
#define BRAKE_CCR4_OFF                  (BRAKE_ARR_TICKS + 1U)               /* 4097 */

/*
 * Voltage thresholds (EXAMPLE FOR 24V PSU - adjust to match your actual supply!)
 * Requirement: UVP < BRAKE_OFF < BRAKE_ON < OVP
 *              and Vbus_nominal (idle PSU) MUST be < VBUS_BRAKE_OFF_V
 */
#define VBUS_UVP_TRIP_V                 8.0f
#define VBUS_BRAKE_OFF_V                12.6f
#define VBUS_BRAKE_ON_V                 13.2f
#define VBUS_BRAKE_FULL_V               13.8f   /* Only used when BRAKE_USE_RAMP == 1 */
#define VBUS_OVP_TRIP_V                 15.0f

/*
 * Duty limits:
 *  - NEVER allow 100% duty: high-side N-MOSFET bootstrap cap C59 (0.1 uF)
 *    needs low-side ON time every PWM cycle to recharge from GVDD.
 */
#define BRAKE_USE_RAMP                  0U      /* 0: Fixed duty On/Off hysteresis | 1: Hysteresis + linear ramp */
#define BRAKE_DUTY_ON                   0.80f   /* Fixed duty when BRAKE_USE_RAMP == 0 */
#define BRAKE_DUTY_MIN                  0.10f   /* Start duty when BRAKE_USE_RAMP == 1 */
#define BRAKE_DUTY_MAX                  0.90f   /* Hard ceiling for bootstrap safety   */

/*
 * Brake resistor thermal protection (I^2*t energy integrator)
 * Example: ODrive stock 2.0 Ohm / 50W aluminum-housed resistor
 */
#define BRAKE_RESISTANCE_OHM            2.0f
#define BRAKE_RATED_POWER_W             50.0f
#define BRAKE_MAX_ENERGY_J              150.0f  /* Trips if net overload accumulates >= 150 J */

/* Consecutive 8 kHz samples (4 * 125 us = 0.5 ms) before latching UVP/OVP */
#define VBUS_FAULT_DEBOUNCE_SAMPLES     4U

typedef enum
{
    BRAKE_FAULT_NONE          = 0U,
    BRAKE_FAULT_BAD_CONFIG    = (1U << 0), /* Invalid threshold order or PSU Vbus >= BRAKE_OFF at startup */
    BRAKE_FAULT_UNDERVOLTAGE  = (1U << 1), /* Vbus <= VBUS_UVP_TRIP_V */
    BRAKE_FAULT_OVERVOLTAGE   = (1U << 2), /* Vbus >= VBUS_OVP_TRIP_V (motor tripped, brake keeps bleeding) */
    BRAKE_FAULT_OVERLOAD      = (1U << 3), /* Resistor thermal budget exceeded (both motor & brake forced OFF) */
    BRAKE_FAULT_DRV_UNSAFE    = (1U << 4)  /* DRV8301 not ready / nFAULT low -> GVDD unsafe for U6 */
} brake_fault_t;

typedef struct
{
    float vbus;
    float duty;
    float energy_j;
    uint32_t ccr3;
    uint32_t ccr4;
    uint32_t faults;
    bool armed;
    bool engaging;
} brake_state_t;

/* Configure TIM2 preload & start timer with both AUX_L and AUX_H strictly OFF */
void brake_init(void);

/* Sanity-check idle Vbus & DRV8301 GVDD readiness before enabling supervision */
bool brake_arm(float vbus_startup, bool drv_ready);

/* Force AUX_L / AUX_H OFF and disarm */
void brake_disarm(void);

/*
 * Run at 8 kHz (Ts = 125 us) in ADC callback.
 * Returns true if motor is allowed to run; false if motor MUST be shut off immediately.
 */
bool brake_update_8khz(float vbus, bool drv_ok);

bool brake_is_armed(void);
bool brake_is_motor_allowed(void);
bool brake_clear_faults(float vbus_now, bool drv_ready);
brake_state_t brake_get_state(void);

#endif /* __BRAKE_H__ */