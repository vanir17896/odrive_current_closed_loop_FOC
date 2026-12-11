#include "brake_resistor.h"
#include "main.h"
#include "tim.h"
#include <math.h>
#include <stddef.h>

#define BR_PERIOD ((uint32_t)TIM_APB1_PERIOD_CLOCKS)
#define BR_DEADTIME ((uint32_t)TIM_APB1_DEADTIME_CLOCKS)
#define BR_OFF (BR_PERIOD + 1U)

static brake_resistor_config_t s_config;
static volatile brake_resistor_state_t s_state;
static bool s_initialized;
static bool s_engaging;
static uint8_t s_prime_samples;

static uint32_t lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}


/* CCR preload + UDIS prevents mixing an old/new pair at a timer boundary.
 * TIM2 has no hardware dead-time generator; never change these independently.
 */
static void write_pair(uint32_t low_off, uint32_t high_on)
{
    uint32_t mask = lock();
    uint32_t udis = TIM2->CR1 & TIM_CR1_UDIS;
    SET_BIT(TIM2->CR1, TIM_CR1_UDIS);
    TIM2->CCR3 = low_off;
    TIM2->CCR4 = high_on;
    if(udis == 0U)
    {
        CLEAR_BIT(TIM2->CR1, TIM_CR1_UDIS);
    }
    __set_PRIMASK(mask);
}


static void output(float duty, bool recharge)
{
    uint32_t high_ticks = (uint32_t)(duty * (float)BR_PERIOD);
    if(high_ticks == 0U)
    {
        write_pair(recharge ? BR_PERIOD - BR_DEADTIME : 0U, BR_OFF);
        s_state.duty = 0.0f;
    }
    else
    {
        uint32_t high_on = BR_PERIOD - high_ticks;
        write_pair(high_on - BR_DEADTIME, high_on);
        s_state.duty = (float)high_ticks / (float)BR_PERIOD;
    }
}


static bool idle_voltage(float vbus)
{
    return isfinite(vbus) && vbus > s_config.undervoltage_v &&
           vbus < s_config.off_v;
}


static bool config_valid(const brake_resistor_config_t *c)
{
    return c != NULL &&
        isfinite(c->undervoltage_v) && isfinite(c->off_v) &&
        isfinite(c->on_v) && isfinite(c->full_v) && isfinite(c->overvoltage_v) &&
        isfinite(c->resistance_min_ohm) && isfinite(c->power_limit_w) &&
        isfinite(c->pulse_current_limit_a) && isfinite(c->duty_limit) &&
        c->undervoltage_v > 0.0f && c->undervoltage_v < c->off_v &&
        c->off_v < c->on_v && c->on_v < c->full_v &&
        c->full_v < c->overvoltage_v && c->resistance_min_ohm > 0.0f &&
        c->power_limit_w > 0.0f && c->pulse_current_limit_a > 0.0f &&
        c->duty_limit > 0.0f && c->duty_limit <
            1.0f - (float)(BR_DEADTIME + 1U) / (float)BR_PERIOD;
}


bool brake_resistor_init(const brake_resistor_config_t *config)
{
    /* Reinitialization must not be used to silently clear faults. */
    if(s_initialized)
    {
        return false;
    }
    if(!config_valid(config) || htim2.Instance != TIM2 || TIM2->PSC != 0U ||
        TIM2->ARR != BR_PERIOD || (TIM2->CR1 & TIM_CR1_CMS) != TIM_COUNTERMODE_CENTERALIGNED3 ||
        (TIM2->CCMR2 & (TIM_CCMR2_OC3M | TIM_CCMR2_OC4M)) !=
            ((TIM_OCMODE_PWM2) | (TIM_OCMODE_PWM2 << 8U)) ||
        (TIM2->CCER & (TIM_CCER_CC3P | TIM_CCER_CC4P)) != TIM_CCER_CC3P)
    {
        s_state.faults = BR_FAULT_CONFIG;
        return false;
    }
    s_config = *config;
    /* The generated timer init must still have both channels disabled. */
    if((TIM2->CCER & (TIM_CCER_CC3E | TIM_CCER_CC4E)) != 0U)
    {
        s_state.faults = BR_FAULT_CONFIG;
        return false;
    }
    CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN | TIM_CR1_UDIS);
    SET_BIT(TIM2->CR1, TIM_CR1_ARPE);
    SET_BIT(TIM2->CCMR2, TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE);
    write_pair(0U, BR_OFF);
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CNT = 0U;
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    SET_BIT(TIM2->CCER, TIM_CCER_CC3E | TIM_CCER_CC4E);
    SET_BIT(TIM2->CR1, TIM_CR1_CEN);
    s_state = (brake_resistor_state_t){0};
    s_initialized = true;
    return true;
}


bool brake_resistor_enable(float vbus, bool gate_supply_ready)
{
    uint32_t mask = lock();
    bool ok = s_initialized && !s_state.enabled && s_state.faults == 0U &&
              idle_voltage(vbus) && gate_supply_ready;
    if(ok)
    {
        s_state.vbus = vbus;
        s_state.enabled = true;
        s_state.bootstrap_ready = false;
        s_prime_samples = 0U;
        s_engaging = false;
        /* Low-side pulses charge C59 before the first high-side pulse. */
        output(0.0f, true);
    }
    __set_PRIMASK(mask);
    return ok;
}


void brake_resistor_disable(void)
{
    uint32_t mask = lock();
    s_state.enabled = false;
    s_state.bootstrap_ready = false;
    s_engaging = false;
    if(s_initialized)
    {
        output(0.0f, false);
    }
    s_state.estimated_power_w = 0.0f;
    __set_PRIMASK(mask);
}


bool brake_resistor_update(float vbus, bool gate_supply_ready)
{
    if(!s_initialized)
    {
        return false;
    }
    s_state.vbus = vbus;
    if(!s_state.enabled)
    {
        return false;
    }
    if(!isfinite(vbus) || vbus <= 0.0f)
    {
        s_state.faults |= BR_FAULT_VBUS;
    }
    if(!gate_supply_ready)
    {
        s_state.faults |= BR_FAULT_GATE_SUPPLY;
    }
    if(isfinite(vbus) && vbus <= s_config.undervoltage_v)
    {
        s_state.faults |= BR_FAULT_UNDERVOLTAGE;
    }
    if(isfinite(vbus) && vbus >= s_config.overvoltage_v)
    {
        s_state.faults |= BR_FAULT_OVERVOLTAGE;
    }
    const uint32_t inhibit = BR_FAULT_CONFIG | BR_FAULT_VBUS |
        BR_FAULT_GATE_SUPPLY | BR_FAULT_UNDERVOLTAGE | BR_FAULT_PULSE_CURRENT;
    if((s_state.faults & inhibit) != 0U)
    {
        output(0.0f, false);
        s_state.bootstrap_ready = false;
        s_state.estimated_power_w = 0.0f;
        return false;
    }
    /* 3 fresh samples = 375 us at 8 kHz, longer than a full TIM2 cycle.
     * Even a sample immediately after enable cannot skip bootstrap priming.
     */
    if(!s_state.bootstrap_ready)
    {
        if(++s_prime_samples < 3U)
        {
            return false;
        }
        s_state.bootstrap_ready = true;
    }
    if(vbus >= s_config.on_v)
    {
        s_engaging = true;
    }
    else if(vbus <= s_config.off_v)
    {
        s_engaging = false;
    }
    float duty = 0.0f;
    if(s_engaging)
    {
        if(vbus / s_config.resistance_min_ohm > s_config.pulse_current_limit_a)
        {
            s_state.faults |= BR_FAULT_PULSE_CURRENT;
            output(0.0f, false);
            s_state.estimated_power_w = 0.0f;
            return false;
        }
        float ratio = (vbus - s_config.off_v) / (s_config.full_v - s_config.off_v);
        if(ratio > 1.0f)
        {
            ratio = 1.0f;
        }
        duty = ratio * s_config.duty_limit;
        float power_duty = s_config.power_limit_w * s_config.resistance_min_ohm / (vbus * vbus);
        if(duty > power_duty)
        {
            duty = power_duty;
        }
    }
    output(duty, true);
    s_state.estimated_power_w = vbus * vbus / s_config.resistance_min_ohm * s_state.duty;
    return s_state.faults == BR_FAULT_NONE;
}


brake_resistor_state_t brake_resistor_get_state(void)
{
    uint32_t mask = lock();
    brake_resistor_state_t result = s_state;
    __set_PRIMASK(mask);
    return result;
}

bool brake_resistor_is_ready(void)
{
    brake_resistor_state_t state = brake_resistor_get_state();
    return state.enabled && state.bootstrap_ready &&
           state.faults == BR_FAULT_NONE;
}


bool brake_resistor_clear_faults(float vbus, bool gate_supply_ready)
{
    uint32_t mask = lock();
    bool ok = s_initialized && !s_state.enabled && idle_voltage(vbus) && gate_supply_ready;
    if(ok)
    {
        s_state.faults = BR_FAULT_NONE;
    }
    __set_PRIMASK(mask);
    return ok;
}
