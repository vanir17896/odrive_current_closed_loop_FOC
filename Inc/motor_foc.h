#ifndef __MOTOR_FOC_H__
#define __MOTOR_FOC_H__

#include <stdbool.h>
#include <stdint.h>
#include "foc_math.h"
#include "stm32f4xx_hal.h"
#include "power_config.h"

/* Safe starting tuning & limits for A2212 1000KV on ODrive v3.6 */
#define MOTOR_FOC_KP_DEFAULT            0.03f
#define MOTOR_FOC_KI_DEFAULT            10.0f
#define MOTOR_FOC_V_LIMIT_DEFAULT       1.5f    /* Raise gradually after PI is tuned */
#define MOTOR_FOC_MAX_REF_CURR_A        2.0f    /* Clamp |Id_ref|, |Iq_ref| */
#define MOTOR_FOC_OVERCURRENT_A         4.0f    /* Software phase OC trip */
#define MOTOR_FOC_VBUS_MIN_V            POWER_VBUS_MIN_V
#define MOTOR_FOC_VBUS_MAX_V            POWER_VBUS_MAX_V

/* TIM2 brake resistor is initialized and enabled before alignment in main. */
#define MOTOR_FOC_USE_BRAKE_RESISTOR    1

#define MOTOR_FOC_VEL_KP_DEFAULT        0.005f   /* A / (rad/s) - khởi đầu nhỏ cho A2212 */
#define MOTOR_FOC_VEL_KI_DEFAULT        0.0f     /* Test Kp trước, sau tăng lên ~0.05f */
#define MOTOR_FOC_VEL_ACCEL_RAD_S2      200.0f   /* Ramp gia tốc tối đa (rad/s^2) */

typedef enum
{
    MOTOR_FOC_MODE_CURRENT = 0,
    MOTOR_FOC_MODE_SPEED   = 1
} motor_foc_mode_t;

typedef enum
{
    MOTOR_FOC_FAULT_NONE        = 0U,
    MOTOR_FOC_FAULT_DRV         = (1U << 0),
    MOTOR_FOC_FAULT_VBUS        = (1U << 1),
    MOTOR_FOC_FAULT_OVERCURRENT = (1U << 2),
    MOTOR_FOC_FAULT_ENCODER     = (1U << 3),
    MOTOR_FOC_FAULT_BRAKE       = (1U << 4),
    MOTOR_FOC_FAULT_NAN         = (1U << 5)
} motor_foc_fault_t;

typedef struct
{
    bool running;
    uint32_t faults;
    float vbus;
    float elec_angle;
    float id_ref;
    float iq_ref;
    float id;
    float iq;
    float vd;
    float vq;
    pwm_duty_t duty;
    uint32_t loop_count;
    motor_foc_mode_t mode;
    float pos_rad;
    float vel_rad_s;
    float vel_ref;
} motor_foc_state_t;

/* Call ONCE in main() AFTER current_offset_calibrate() and encoder_align().
 * Brake updates already run from the ADC callback before this initialization.
 * After this, do NOT call encoder_update() from while(1) (SPI3 is owned by ADC ISR).
 */
void motor_foc_init(void);

/* Verify ready & no latched faults, reset PI, zero refs, enable PWM */
bool motor_foc_start(void);

/* Disable PWM, reset PI, zero refs (keeps latched faults for inspection) */
void motor_foc_stop(void);

/* Clear latched faults when motor is stopped and nFAULT is HIGH */
bool motor_foc_clear_faults(void);

/* Set Id_ref and Iq_ref (clamped to +/- MOTOR_FOC_MAX_REF_CURR_A) */
void motor_foc_set_current_ref(float id_ref, float iq_ref);

/* Convenience for torque mode: Id_ref = 0, Iq_ref = iq_ref */
void motor_foc_set_iq_ref(float iq_ref);

/* Update PI gains / voltage limit (useful for tuning in GDB) */
void motor_foc_set_pi(float kp, float ki, float v_limit);

/* Call inside HAL_ADCEx_InjectedConvCpltCallback() */
void motor_foc_on_adc_irq(ADC_HandleTypeDef *hadc);

/* Consistent snapshot for main() / GDB inspection */
motor_foc_state_t motor_foc_get_state(void);

void motor_foc_set_mode(motor_foc_mode_t mode);
void motor_foc_set_vel_ref(float vel_rad_s);
void motor_foc_set_vel_pi(float kp, float ki);

#endif
