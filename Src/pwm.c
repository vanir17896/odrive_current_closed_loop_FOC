#include "pwm.h"
#include "main.h"
#include "tim.h"

static void pwm_set_neutral_compare(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_NEUTRAL_COMPARE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_NEUTRAL_COMPARE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, PWM_NEUTRAL_COMPARE);
}


void pwm_init(void)
{
    // Set MOE = 0
    __HAL_TIM_DISABLE(&htim1);
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

    // Enable ARR Preload to update CCR1/2/3 simutaneously
    SET_BIT(TIM1 -> CR1, TIM_CR1_ARPE);
    SET_BIT(TIM1 -> CCMR1, TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    SET_BIT(TIM1 -> CCMR2, TIM_CCMR2_OC3PE);

    // Value compare = 50%, 0V
    // Reset CNT = 0
    pwm_set_neutral_compare();
    __HAL_TIM_SET_COUNTER(&htim1, 0U);

    // Enable 6 channels CH1/1N, CH2/2N, CH3/3N 
    //instead of usign HAL_TIM_PWM_Start because this function will set MOE = 1
    SET_BIT(TIM1->CCER,
        TIM_CCER_CC1E | TIM_CCER_CC1NE |
        TIM_CCER_CC2E | TIM_CCER_CC2NE |
        TIM_CCER_CC3E | TIM_CCER_CC3NE);


    TIM1 -> EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);


    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

}


void pwm_sampling_start(void)
{
    // MOE = 0
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

    __HAL_TIM_ENABLE(&htim1);
}

void pwm_outputs_off(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
    pwm_set_neutral_compare();
}

void pwm_outputs_on(void)
{
    pwm_set_neutral_compare();
    __HAL_TIM_MOE_ENABLE(&htim1);
}

bool pwm_is_bottom_sample(void)
{
    // When CNT = 0 & DIR = 0  ==> Mosfet below is on => VALID
    // When CNT = ARR & DIR = 1 ==> Invalid, don't care
    return (READ_BIT(TIM1 -> CR1, TIM_CR1_DIR) == 0U);
}


bool pwm_outputs_is_enabled(void)
{
    return (READ_BIT(TIM1->BDTR, TIM_BDTR_MOE) != 0U);
}


static uint32_t pwm_duty_to_ccr(float duty)
{
    if(duty != duty)
    {
        return PWM_NEUTRAL_COMPARE;
    }

    if(duty < PWM_DUTY_MIN)
    {
        duty = PWM_DUTY_MIN;
    }

    if(duty > PWM_DUTY_MAX)
    {
        duty = PWM_DUTY_MAX;
    }

    return (uint32_t)((1.0f - duty) * (float)PWM_PERIOD_TICKS + 0.5f);
}

void pwm_write(float duty_a, float duty_b, float duty_c)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_duty_to_ccr(duty_a));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_duty_to_ccr(duty_b));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_duty_to_ccr(duty_c));
}











