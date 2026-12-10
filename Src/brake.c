#include "brake.h"
#include "tim.h"
#include "pwm.h"

static volatile float s_vbus = 0.0f;
static volatile float s_duty = 0.0f;
static volatile float s_energy_j = 0.0f;
static volatile uint32_t s_ccr3 = 0U;
static volatile uint32_t s_ccr4 = BRAKE_CCR4_OFF;
static volatile uint32_t s_faults = BRAKE_FAULT_NONE;

static volatile bool s_armed = false;
static volatile bool s_engaging = false;

static uint8_t s_ovp_cnt = 0U;
static uint8_t s_uvp_cnt = 0U;

/*
 * Atomically write (CCR3, CCR4) with hard mathematical dead-time invariant:
 *   0 <= CCR3 <= 4056
 *   40 <= CCR4 <= 4097
 *   CCR4 - CCR3 >= 40 ticks (~476 ns)
 */
static void brake_write_ccr_atomic(uint32_t ccr3, uint32_t ccr4)
{
    if (ccr3 > BRAKE_CCR3_MAX_SAFE)
    {
        ccr3 = BRAKE_CCR3_MAX_SAFE;
    }

    if (ccr4 < (ccr3 + BRAKE_DEADTIME_TICKS))
    {
        ccr4 = ccr3 + BRAKE_DEADTIME_TICKS;
    }

    if (ccr4 > BRAKE_CCR4_OFF)
    {
        ccr4 = BRAKE_CCR4_OFF;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    SET_BIT(TIM2->CR1, TIM_CR1_UDIS);
    TIM2->CCR3 = ccr3;
    TIM2->CCR4 = ccr4;
    CLEAR_BIT(TIM2->CR1, TIM_CR1_UDIS);
    if (primask == 0U)
    {
        __enable_irq();
    }

    s_ccr3 = ccr3;
    s_ccr4 = ccr4;
}

static void brake_hw_off(void)
{
    s_duty = 0.0f;
    s_engaging = false;
    brake_write_ccr_atomic(0U, BRAKE_CCR4_OFF);
}

static void brake_apply_duty(float duty)
{
    /* NaN or <= 0 -> both high-side and low-side strictly OFF */
    if (!(duty > 0.0f))
    {
        s_duty = 0.0f;
        brake_write_ccr_atomic(0U, BRAKE_CCR4_OFF);
        return;
    }

    if (duty > BRAKE_DUTY_MAX)
    {
        duty = BRAKE_DUTY_MAX;
    }

    /*
     * CH4 (AUX_H) is ON when CNT >= CCR4.
     * For d in (0, 0.90]:
     *   ccr4 is in [410 .. 4096]
     *   ccr3 = ccr4 - 40 is in [370 .. 4056]
     */
    uint32_t ccr4 = (uint32_t)((1.0f - duty) * (float)BRAKE_ARR_TICKS + 0.5f);
    if (ccr4 < (BRAKE_DEADTIME_TICKS + 1U))
    {
        ccr4 = BRAKE_DEADTIME_TICKS + 1U;
    }
    if (ccr4 > BRAKE_ARR_TICKS)
    {
        ccr4 = BRAKE_ARR_TICKS;
    }

    uint32_t ccr3 = ccr4 - BRAKE_DEADTIME_TICKS;

    s_duty = duty;
    brake_write_ccr_atomic(ccr3, ccr4);
}

static bool brake_thresholds_valid(void)
{
    if (!(VBUS_UVP_TRIP_V < VBUS_BRAKE_OFF_V)) { return false; }
    if (!(VBUS_BRAKE_OFF_V < VBUS_BRAKE_ON_V)) { return false; }
    if (!(VBUS_BRAKE_ON_V < VBUS_OVP_TRIP_V))  { return false; }
#if (BRAKE_USE_RAMP != 0U)
    if (!(VBUS_BRAKE_ON_V < VBUS_BRAKE_FULL_V)) { return false; }
#endif
    return true;
}

void brake_init(void)
{
    s_armed = false;
    s_engaging = false;
    s_duty = 0.0f;
    s_energy_j = 0.0f;
    s_faults = BRAKE_FAULT_NONE;
    s_ovp_cnt = 0U;
    s_uvp_cnt = 0U;

    /* Stop TIM2 and disable CH3/CH4 outputs during setup */
    __HAL_TIM_DISABLE(&htim2);
    CLEAR_BIT(TIM2->CCER, TIM_CCER_CC3E | TIM_CCER_CC4E);

    /* Safe OFF values before enabling preload */
    TIM2->CCR3 = 0U;
    TIM2->CCR4 = BRAKE_CCR4_OFF;
    s_ccr3 = 0U;
    s_ccr4 = BRAKE_CCR4_OFF;

    /* Enable ARR, CCR3, CCR4 preload so updates only latch at counter boundaries */
    SET_BIT(TIM2->CR1, TIM_CR1_ARPE);
    SET_BIT(TIM2->CCMR2, TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE);

    /* Force shadow register reload, reset counter */
    TIM2->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    /* Enable CH3 (AUX_L) and CH4 (AUX_H) outputs, then start TIM2 */
    SET_BIT(TIM2->CCER, TIM_CCER_CC3E | TIM_CCER_CC4E);
    __HAL_TIM_ENABLE(&htim2);
}

bool brake_arm(float vbus_startup, bool drv_ready)
{
    brake_hw_off();
    s_vbus = vbus_startup;
    s_ovp_cnt = 0U;
    s_uvp_cnt = 0U;

    if (!drv_ready)
    {
        s_faults |= BRAKE_FAULT_DRV_UNSAFE;
        s_armed = false;
        return false;
    }

    /*
     * Startup sanity check:
     * Prevent continuous dumping of the DC PSU into R_brake if thresholds are misconfigured!
     */
    if (!brake_thresholds_valid() ||
        !(vbus_startup > VBUS_UVP_TRIP_V) ||
        !(vbus_startup < VBUS_BRAKE_OFF_V))
    {
        s_faults |= BRAKE_FAULT_BAD_CONFIG;
        s_armed = false;
        return false;
    }

    s_faults = BRAKE_FAULT_NONE;
    s_armed = true;
    return true;
}

void brake_disarm(void)
{
    s_armed = false;
    brake_hw_off();
}

bool brake_update_8khz(float vbus, bool drv_ok)
{
    s_vbus = vbus;

    /* 1. Without valid DRV8301 / GVDD (~11V), U6 cannot drive MOSFET gates safely */
    if (!s_armed || !drv_ok || (vbus != vbus))
    {
        if (!drv_ok)
        {
            s_faults |= BRAKE_FAULT_DRV_UNSAFE;
        }
        brake_hw_off();
        return false;
    }

    /* 2. Debounced Overvoltage / Undervoltage detection (latched for motor) */
    if (vbus >= VBUS_OVP_TRIP_V)
    {
        if (s_ovp_cnt < VBUS_FAULT_DEBOUNCE_SAMPLES) { s_ovp_cnt++; }
        if (s_ovp_cnt >= VBUS_FAULT_DEBOUNCE_SAMPLES)
        {
            s_faults |= BRAKE_FAULT_OVERVOLTAGE;
        }
    }
    else
    {
        s_ovp_cnt = 0U;
    }

    if (vbus <= VBUS_UVP_TRIP_V)
    {
        if (s_uvp_cnt < VBUS_FAULT_DEBOUNCE_SAMPLES) { s_uvp_cnt++; }
        if (s_uvp_cnt >= VBUS_FAULT_DEBOUNCE_SAMPLES)
        {
            s_faults |= BRAKE_FAULT_UNDERVOLTAGE;
        }
    }
    else
    {
        s_uvp_cnt = 0U;
    }

    /* 3. If thermal overload or config fault latched -> force brake OFF too */
    if ((s_faults & (BRAKE_FAULT_OVERLOAD | BRAKE_FAULT_BAD_CONFIG)) != 0U)
    {
        brake_hw_off();
        return false;
    }

    /*
     * 4. Hysteresis control:
     *    Note: Even if BRAKE_FAULT_OVERVOLTAGE is latched (motor turned OFF),
     *    we KEEP running the brake resistor here until Vbus drops <= VBUS_BRAKE_OFF_V.
     */
    if (vbus >= VBUS_BRAKE_ON_V)
    {
        s_engaging = true;
    }
    else if (vbus <= VBUS_BRAKE_OFF_V)
    {
        s_engaging = false;
    }

    float cmd_duty = 0.0f;
    if (s_engaging)
    {
#if (BRAKE_USE_RAMP == 0U)
        cmd_duty = BRAKE_DUTY_ON;
#else
        if (vbus <= VBUS_BRAKE_ON_V)
        {
            cmd_duty = BRAKE_DUTY_MIN;
        }
        else
        {
            float ratio = (vbus - VBUS_BRAKE_ON_V) / (VBUS_BRAKE_FULL_V - VBUS_BRAKE_ON_V);
            if (ratio > 1.0f) { ratio = 1.0f; }
            cmd_duty = BRAKE_DUTY_MIN + ratio * (BRAKE_DUTY_MAX - BRAKE_DUTY_MIN);
        }
#endif
        if (cmd_duty > BRAKE_DUTY_MAX)
        {
            cmd_duty = BRAKE_DUTY_MAX;
        }
    }

    /* 5. Thermal energy integrator (I^2*t protection for brake resistor) */
    float p_inst_w = ((vbus * vbus) / BRAKE_RESISTANCE_OHM) * cmd_duty;
    float e_next = s_energy_j + (p_inst_w - BRAKE_RATED_POWER_W) * PWM_CURRENT_LOOP_TS;
    if (e_next < 0.0f)
    {
        e_next = 0.0f;
    }
    s_energy_j = e_next;

    if (e_next >= BRAKE_MAX_ENERGY_J)
    {
        s_faults |= BRAKE_FAULT_OVERLOAD;
        brake_hw_off();
        return false;
    }

    /* 6. Output complementary PWM with dead-time to TIM2 */
    brake_apply_duty(cmd_duty);

    /* Motor may run ONLY when zero faults are latched */
    return (s_faults == BRAKE_FAULT_NONE);
}

bool brake_is_armed(void)
{
    return s_armed;
}

bool brake_is_motor_allowed(void)
{
    return (s_armed && (s_faults == BRAKE_FAULT_NONE));
}

bool brake_clear_faults(float vbus_now, bool drv_ready)
{
    /* Only allow clearing after resistor cooled down and Vbus is back in safe idle band */
    if (!drv_ready || (s_energy_j > (0.25f * BRAKE_MAX_ENERGY_J)))
    {
        return false;
    }
    if (!(vbus_now > VBUS_UVP_TRIP_V) || !(vbus_now < VBUS_BRAKE_OFF_V))
    {
        return false;
    }

    s_faults = BRAKE_FAULT_NONE;
    s_ovp_cnt = 0U;
    s_uvp_cnt = 0U;
    return true;
}

brake_state_t brake_get_state(void)
{
    brake_state_t st;
    st.vbus = s_vbus;
    st.duty = s_duty;
    st.energy_j = s_energy_j;
    st.ccr3 = s_ccr3;
    st.ccr4 = s_ccr4;
    st.faults = s_faults;
    st.armed = s_armed;
    st.engaging = s_engaging;
    return st;
}