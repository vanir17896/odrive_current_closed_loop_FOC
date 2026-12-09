#include "current_sense.h"
#include "adc.h"
#include "pwm.h"
#include "drv8301.h"

static volatile uint16_t s_raw_ib = 0U;
static volatile uint16_t s_raw_ic = 0U;
static volatile uint16_t s_raw_vbus = 0U;
static volatile bool s_got_ib = 0U;
static volatile bool s_got_ic = 0U;


static volatile bool s_calibrating = false;
static volatile uint32_t s_cal_count = 0U;
static volatile uint32_t s_cal_sum_ib = 0U;
static volatile uint32_t s_cal_sum_ic = 0U;


static volatile uint32_t s_sample_count = 0U;
static float s_offset_ib = 2048.0f;
static float s_offset_ic = 2048.0f;
static bool s_offset_valid = false;


bool adc_start(void)
{
    s_got_ib = false;
    s_got_ic = false;
    s_sample_count = 0U;

    /* ADC1 - Vbus: trigger by TIM1 ; store in JDR1 */
    if(HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK)
    {
        return false;
    }

    /* ADC2 - Ib ; ADC3 - Ic */
    if(HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
    {
        return false;
    }
        if(HAL_ADCEx_InjectedStart_IT(&hadc3) != HAL_OK)
    {
        return false;
    }

    return true;
}

bool current_sense_on_adc_irq(ADC_HandleTypeDef *hadc)
{
    if(!pwm_is_bottom_sample())
    {
        s_got_ib = false;
        s_got_ic = false;
        return false;
    }

    if(hadc->Instance == ADC2)
    {
        s_raw_ib = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
        s_got_ib = true;
    }
    else if(hadc ->Instance == ADC3)
    {
        s_raw_ic = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
        s_got_ic = true;
    }
    else
    {
        return false;
    }

    /* Wait until both Ib, Ic */
    if(!(s_got_ib && s_got_ic))
    {
        return false;
    }

    s_got_ib = false;
    s_got_ic = false;
    s_raw_vbus = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    s_sample_count++;

    if(s_calibrating)
    {
        // average value / 512
        s_cal_sum_ib += (uint32_t)s_raw_ib;
        s_cal_sum_ic += (uint32_t)s_raw_ic;
        s_cal_count++;

        if(s_cal_count >= CURRENT_OFFSET_SAMPLES)
        {
            s_calibrating = false;
        }

        return false;
    }

    return true;

}

bool current_offset_calibrate(void)
{
    /* Power must be 0A */
    if(pwm_outputs_is_enabled())
    {
        return false;
    }

    //reset 
    s_offset_valid = false;
    s_calibrating = false;
    s_cal_count = 0U;
    s_cal_sum_ib = 0U;
    s_cal_sum_ic = 0U;

    HAL_Delay(10U);

    uint32_t start_ms = HAL_GetTick();
    s_calibrating = true;

    while(s_calibrating)
    {
        if((HAL_GetTick() - start_ms) >= CURRENT_OFFSET_TIMEOUT_MS)
        {
            s_calibrating = false;
            return false;
        }
    }

    if(s_cal_count < CURRENT_OFFSET_SAMPLES)
    {
        return false;
    }

    float off_ib = (float)s_cal_sum_ib / (float)CURRENT_OFFSET_SAMPLES;
    float off_ic = (float)s_cal_sum_ic / (float)CURRENT_OFFSET_SAMPLES;

    /* check if offset near 2048 */
    if((off_ib < CURRENT_OFFSET_MIN_COUNTS) || (off_ib > CURRENT_OFFSET_MAX_COUNTS) ||
        (off_ic < CURRENT_OFFSET_MIN_COUNTS) || (off_ic > CURRENT_OFFSET_MAX_COUNTS)    
        )
    {
        return false;
    }

    s_offset_ib = off_ib;
    s_offset_ic = off_ic;
    s_offset_valid = true;

    return true;

}

bool current_sense_is_calibrated(void)
{
    return s_offset_valid;
}

current_sense_state_t current_sense_get_state(void)
{
    current_sense_state_t st;
    st.raw_ib = s_raw_ib;
    st.raw_ic = s_raw_ic;
    st.raw_vbus = s_raw_vbus;
    st.offset_ib = s_offset_ib;
    st.offset_ic = s_offset_ic;
    st.sample_count = s_sample_count;
    st.calibrated  = s_offset_valid;
    return st;
}



float read_vbus(void)
{
    return ((float)s_raw_vbus * (ADC_VREF_V / ADC_FULL_SCALE)) * VBUS_DIVIDER_RATIO;
}

phase_currents_t read_phase_currents(void)
{
    const float adc_to_amp = CURRENT_SENSE_SIGN * (ADC_VREF_V / ADC_FULL_SCALE) / (DRV8301_SHUNT_GAIN * SHUNT_RESISTANCE_OHM);

    phase_currents_t cur;
    cur.ib = ((float)s_raw_ib - s_offset_ib) * adc_to_amp;
    cur.ic = ((float)s_raw_ic - s_offset_ic) * adc_to_amp;
    cur.ia = -cur.ib - cur.ic;
    return cur;
}















