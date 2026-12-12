#include "motor_foc.h"
#include "main.h"
#include "drv8301.h"
#include "pwm.h"
#include "current_sense.h"
#include "encoder.h"
#include "encoder_align.h"
#include "pi_controller.h"

#if MOTOR_FOC_USE_BRAKE_RESISTOR
#include "brake_resistor.h"
#endif
#include <math.h>

static pi_ctrl_t s_pi_d;
static pi_ctrl_t s_pi_q;

static volatile bool s_initialized = false;
static volatile bool s_running = false;
static volatile uint32_t s_faults = MOTOR_FOC_FAULT_NONE;
static volatile float s_id_ref = 0.0f;
static volatile float s_iq_ref = 0.0f;
static volatile motor_foc_state_t s_state = {0};

static pi_ctrl_t s_pi_vel;
static volatile motor_foc_mode_t s_mode = MOTOR_FOC_MODE_CURRENT;
static volatile float s_vel_ref = 0.0f;
static volatile float s_vel_ramp = 0.0f;


static uint32_t irq_lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void irq_unlock(uint32_t mask)
{
    __set_PRIMASK(mask);
}

static float clampf(float val, float min_v, float max_v)
{
    if (val > max_v) { return max_v; }
    if (val < min_v) { return min_v; }
    return val;
}

static void foc_trip(uint32_t fault_bit)
{
    pwm_outputs_off();
    s_running = false;
    s_faults |= fault_bit;
    s_id_ref = 0.0f;
    s_iq_ref = 0.0f;
    s_vel_ref = 0.0f;
    s_vel_ramp = 0.0f;
    pi_reset(&s_pi_d);
    pi_reset(&s_pi_q);
    pi_reset(&s_pi_vel);

    s_state.running = false;
    s_state.faults = s_faults;
    s_state.id_ref = 0.0f;
    s_state.iq_ref = 0.0f;
    s_state.vel_ref = 0.0f;
    s_state.vd = 0.0f;
    s_state.vq = 0.0f;
}

void motor_foc_init(void)
{
    uint32_t mask = irq_lock();

    pwm_outputs_off();
    s_running = false;
    s_faults = MOTOR_FOC_FAULT_NONE;
    s_id_ref = 0.0f;
    s_iq_ref = 0.0f;
    s_mode = MOTOR_FOC_MODE_CURRENT;
    s_vel_ref = 0.0f;
    s_vel_ramp = 0.0f;
    s_state = (motor_foc_state_t){0};

    encoder_pll_reset();

    pi_init(&s_pi_d,
            MOTOR_FOC_KP_DEFAULT,
            MOTOR_FOC_KI_DEFAULT,
            PWM_CURRENT_LOOP_TS,
            -MOTOR_FOC_V_LIMIT_DEFAULT,
            MOTOR_FOC_V_LIMIT_DEFAULT);
    pi_init(&s_pi_q,
            MOTOR_FOC_KP_DEFAULT,
            MOTOR_FOC_KI_DEFAULT,
            PWM_CURRENT_LOOP_TS,
            -MOTOR_FOC_V_LIMIT_DEFAULT,
            MOTOR_FOC_V_LIMIT_DEFAULT);
    pi_init(&s_pi_vel,
            MOTOR_FOC_VEL_KP_DEFAULT,
            MOTOR_FOC_VEL_KI_DEFAULT,
            PWM_CURRENT_LOOP_TS,
            -MOTOR_FOC_MAX_REF_CURR_A,
            MOTOR_FOC_MAX_REF_CURR_A);

    s_initialized = true;
    irq_unlock(mask);
}

bool motor_foc_start(void)
{
    uint32_t mask = irq_lock();

    bool ok = s_initialized &&
              !s_running &&
              (s_faults == MOTOR_FOC_FAULT_NONE) &&
              drv8301_is_ready() &&
              current_sense_is_calibrated() &&
              encoder_align_is_done() &&
              (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET);

#if MOTOR_FOC_USE_BRAKE_RESISTOR
    ok = ok && brake_resistor_is_ready();
#endif

    if (ok)
    {
        s_id_ref = 0.0f;
        s_iq_ref = 0.0f;
        s_vel_ref = 0.0f;
        s_vel_ramp = encoder_get_vel_rad_s();
        pi_reset(&s_pi_d);
        pi_reset(&s_pi_q);
        pi_reset(&s_pi_vel);
        pwm_outputs_on();
        s_running = true;
        s_state.running = true;
        s_state.vel_ref = 0.0f;
    }

    irq_unlock(mask);
    return ok;
}

void motor_foc_stop(void)
{
    uint32_t mask = irq_lock();

    pwm_outputs_off();
    s_running = false;
    s_id_ref = 0.0f;
    s_iq_ref = 0.0f;
    s_vel_ref = 0.0f;
    s_vel_ramp = 0.0f;
    pi_reset(&s_pi_d);
    pi_reset(&s_pi_q);
    pi_reset(&s_pi_vel);

    s_state.running = false;
    s_state.id_ref = 0.0f;
    s_state.iq_ref = 0.0f;
    s_state.vel_ref = 0.0f;
    s_state.vd = 0.0f;
    s_state.vq = 0.0f;

    irq_unlock(mask);
}

bool motor_foc_clear_faults(void)
{
    uint32_t mask = irq_lock();

    bool ok = s_initialized &&
              !s_running &&
              (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET);
    if (ok)
    {
        s_faults = MOTOR_FOC_FAULT_NONE;
        s_state.faults = MOTOR_FOC_FAULT_NONE;
    }

    irq_unlock(mask);
    return ok;
}

void motor_foc_set_current_ref(float id_ref, float iq_ref)
{
    if (!isfinite(id_ref) || !isfinite(iq_ref))
    {
        return;
    }

    float id = clampf(id_ref, -MOTOR_FOC_MAX_REF_CURR_A, MOTOR_FOC_MAX_REF_CURR_A);
    float iq = clampf(iq_ref, -MOTOR_FOC_MAX_REF_CURR_A, MOTOR_FOC_MAX_REF_CURR_A);

    uint32_t mask = irq_lock();
    s_id_ref = id;
    s_iq_ref = iq;
    irq_unlock(mask);
}

void motor_foc_set_iq_ref(float iq_ref)
{
    motor_foc_set_current_ref(0.0f, iq_ref);
}

void motor_foc_set_pi(float kp, float ki, float v_limit)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(v_limit) ||
        (kp < 0.0f) || (ki < 0.0f) || (v_limit <= 0.0f))
    {
        return;
    }

    uint32_t mask = irq_lock();
    s_pi_d.kp = kp;
    s_pi_d.ki = ki;
    s_pi_q.kp = kp;
    s_pi_q.ki = ki;
    pi_set_limits(&s_pi_d, -v_limit, v_limit);
    pi_set_limits(&s_pi_q, -v_limit, v_limit);
    irq_unlock(mask);
}

void motor_foc_set_mode(motor_foc_mode_t mode)
{
    if ((mode != MOTOR_FOC_MODE_CURRENT) && (mode != MOTOR_FOC_MODE_SPEED))
    {
        return;
    }

    uint32_t mask = irq_lock();
    if (s_mode != mode)
    {
        s_mode = mode;
        pi_reset(&s_pi_vel);
        s_vel_ramp = encoder_get_vel_rad_s();
        s_state.mode = mode;
    }
    irq_unlock(mask);
}

void motor_foc_set_vel_ref(float vel_rad_s)
{
    if (!isfinite(vel_rad_s))
    {
        return;
    }

    uint32_t mask = irq_lock();
    s_vel_ref = vel_rad_s;
    irq_unlock(mask);
}

void motor_foc_set_vel_pi(float kp, float ki)
{
    if (!isfinite(kp) || !isfinite(ki) || (kp < 0.0f) || (ki < 0.0f))
    {
        return;
    }

    uint32_t mask = irq_lock();
    s_pi_vel.kp = kp;
    s_pi_vel.ki = ki;
    irq_unlock(mask);
}

static void current_loop(void)
{
    bool nfault_ok = (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET);
    float vbus = read_vbus();
    phase_currents_t cur = read_phase_currents();
    bool enc_ok = encoder_update();
    if (enc_ok)
    {
        encoder_pll_update(PWM_CURRENT_LOOP_TS);
    }
    float theta_e = get_electrical_angle();
    float pos_rad = encoder_get_pos_rad();
    float vel_rad_s = encoder_get_vel_rad_s();

    s_state.vbus = vbus;
    s_state.elec_angle = theta_e;
    s_state.pos_rad = pos_rad;
    s_state.vel_rad_s = vel_rad_s;
    s_state.mode = s_mode;
    s_state.vel_ref = s_vel_ref;
    s_state.loop_count++;

    if (!s_running)
    {
        return;
    }

    /* 1. Fast fault checks */
    if (!nfault_ok)
    {
        foc_trip(MOTOR_FOC_FAULT_DRV);
        return;
    }
    if (!isfinite(vbus) || (vbus < MOTOR_FOC_VBUS_MIN_V) || (vbus > MOTOR_FOC_VBUS_MAX_V))
    {
        foc_trip(MOTOR_FOC_FAULT_VBUS);
        return;
    }
    if (!isfinite(cur.ia) || !isfinite(cur.ib) || !isfinite(cur.ic))
    {
        foc_trip(MOTOR_FOC_FAULT_NAN);
        return;
    }
    if ((fabsf(cur.ia) > MOTOR_FOC_OVERCURRENT_A) ||
        (fabsf(cur.ib) > MOTOR_FOC_OVERCURRENT_A) ||
        (fabsf(cur.ic) > MOTOR_FOC_OVERCURRENT_A))
    {
        foc_trip(MOTOR_FOC_FAULT_OVERCURRENT);
        return;
    }
    if (!enc_ok)
    {
        foc_trip(MOTOR_FOC_FAULT_ENCODER);
        return;
    }
    /* 2. Clarke + Park -> Id, Iq */
    float s = sinf(theta_e);
    float c = cosf(theta_e);
    dq_frame_t idq = park(clarke(cur.ia, cur.ib), s, c);

    /* 3. Speed PI (if SPEED mode) + Current PI controllers */
    float id_ref = s_id_ref;
    float iq_ref = s_iq_ref;
    if (s_mode == MOTOR_FOC_MODE_SPEED)
    {
        float step = MOTOR_FOC_VEL_ACCEL_RAD_S2 * PWM_CURRENT_LOOP_TS;
        float target = s_vel_ref;
        if (target > (s_vel_ramp + step))
        {
            s_vel_ramp += step;
        }
        else if (target < (s_vel_ramp - step))
        {
            s_vel_ramp -= step;
        }
        else
        {
            s_vel_ramp = target;
        }

        id_ref = 0.0f;
        iq_ref = pi_update(&s_pi_vel, s_vel_ramp - vel_rad_s);
    }
    dq_frame_t vdq;
    vdq.d = pi_update(&s_pi_d, id_ref - idq.d);
    vdq.q = pi_update(&s_pi_q, iq_ref - idq.q);

    /* 4. Voltage limit + Inverse Park + SVPWM + PWM write */
    (void)limit_voltage(&vdq, vbus);
    ab_frame_t vab = inverse_park(vdq, s, c);
    pwm_duty_t duty = svpwm(vab, vbus);
    pwm_write(duty.a, duty.b, duty.c);

    /* 5. Update telemetry snapshot */
    s_state.id_ref = id_ref;
    s_state.iq_ref = iq_ref;
    s_state.id = idq.d;
    s_state.iq = idq.q;
    s_state.vd = vdq.d;
    s_state.vq = vdq.q;
    s_state.duty = duty;
    s_state.faults = s_faults;
}

void motor_foc_on_adc_irq(ADC_HandleTypeDef *hadc)
{
    if (!current_sense_on_adc_irq(hadc))
    {
        return;
    }
#if MOTOR_FOC_USE_BRAKE_RESISTOR
    /* Service every fresh sample, including BEFORE FOC initialization (align)
     * and AFTER motor stop/fault. Do not access encoder SPI before FOC init.
     */
    if (!brake_resistor_update(read_vbus(), drv8301_gate_supply_is_ready()))
    {
        if (s_initialized && s_running)
        {
            foc_trip(MOTOR_FOC_FAULT_BRAKE);
        }
        else
        {
            pwm_outputs_off();
        }
        return;
    }
#endif
    if (!s_initialized)
    {
        return;
    }
    current_loop();
}

motor_foc_state_t motor_foc_get_state(void)
{
    uint32_t mask = irq_lock();
    motor_foc_state_t snap = s_state;
    irq_unlock(mask);
    return snap;
}
