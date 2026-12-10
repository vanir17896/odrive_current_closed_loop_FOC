#ifndef __PWM_H__
#define __PWM_H__

#include <stdbool.h>
#include <stdint.h>

/*
 * TIM1 (M0) configuration:
 *  - Clock: 168 MHz, Center-Aligned 3, ARR = 3500 -> f_PWM = 24 kHz
 *  - RCR = 2 -> TRGO (Update) = 16 kHz, alternating bottom (CNT=0) & top (CNT=ARR)
 *  - Bottom samples only (low-side FETs ON in PWM2) -> f_sample = 8 kHz (Ts = 125 us)
 */
#define PWM_PERIOD_TICKS        ((uint32_t)TIM_1_8_PERIOD_CLOCKS) //3500
#define PWM_NEUTRAL_COMPARE     (PWM_PERIOD_TICKS / 2U)
#define PWM_FREQ_HZ             ((float)TIM_1_8_CLOCK_HZ / (2.0f * (float)TIM_1_8_PERIOD_CLOCKS))
#define PWM_CURRENT_LOOP_HZ     (PWM_FREQ_HZ / (float)(TIM_1_8_RCR + 1U))
#define PWM_CURRENT_LOOP_TS     (1.0f / PWM_CURRENT_LOOP_HZ)


#define PWM_DUTY_MIN            0.04f
#define PWM_DUTY_MAX            0.96f




/* config TIM1 to activate TRGO ADC, keep MOE = 0 */
void pwm_init(void);

/* enable TIM1; MOE = 0 */
void pwm_sampling_start(void);

/* Shutdown TIM1 - MOE = 0 ; CCR = 50% */
void pwm_outputs_off(void);

/* Turn on TIM1 - MOE = 1 */
void pwm_outputs_on(void);

/* Check MOE on/off ? */
bool pwm_outputs_is_enabled(void);


bool pwm_is_bottom_sample(void);


/* Write 3-phase duties [0..1] to TIM1 CH1/CH2/CH3 (PWM2 mode) */
void pwm_write(float duty_a, float duty_b, float duty_c);














#endif