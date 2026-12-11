#include "encoder_align.h"
#include "main.h"
#include "drv8301.h"
#include "pwm.h"
#include "current_sense.h"
#include "encoder.h"
#include "foc_math.h"
#include "motor_foc.h"
#if MOTOR_FOC_USE_BRAKE_RESISTOR
#include "brake_resistor.h"
#endif
#include <math.h>
#include <stddef.h>

#define ALIGN_PI                3.14159265359f
#define ALIGN_RAMP_STEPS        40U
#define ALIGN_RAMP_DELAY_MS     5U
#define ALIGN_HOLD_ZERO_STEPS   60U
#define ALIGN_HOLD_END_STEPS    30U
#define ALIGN_HOLD_DELAY_MS     5U
#define ALIGN_SWEEP_STEPS       400U
#define ALIGN_SWEEP_DELAY_MS    3U
#define ALIGN_MIN_DELTA_MECH    0.05f

static encoder_align_state_t s_state = {0};

static float wrap_pi(float angle)
{
    while (angle > ALIGN_PI)
    {
        angle -= ENCODER_TWO_PI;
    }
    while (angle < -ALIGN_PI)
    {
        angle += ENCODER_TWO_PI;
    }
    return angle;
}

static bool align_fail(encoder_align_status_t status)
{
    pwm_outputs_off();
    s_state.status = status;
    s_state.aligned = false;
    return false;
}

static void apply_dq_voltage(float vd, float vq, float theta_elec, float vbus)
{
    dq_frame_t vdq = { vd, vq };
    limit_voltage(&vdq, vbus);
    ab_frame_t vab = inverse_park(vdq, sinf(theta_elec), cosf(theta_elec));
    pwm_duty_t d = svpwm(vab, vbus);
    pwm_write(d.a, d.b, d.c);
}

static bool align_safety_check(float *vbus_out, float *mech_out)
{
#if MOTOR_FOC_USE_BRAKE_RESISTOR
    if (!brake_resistor_is_ready())
    {
        return align_fail(ENCODER_ALIGN_ERR_BRAKE);
    }
#endif
    if (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET)
    {
        return align_fail(ENCODER_ALIGN_ERR_DRV_FAULT);
    }

    float vbus = read_vbus();
    if (!isfinite(vbus) ||
        (vbus < ENCODER_ALIGN_VBUS_MIN_V) ||
        (vbus > ENCODER_ALIGN_VBUS_MAX_V))
    {
        return align_fail(ENCODER_ALIGN_ERR_VBUS);
    }

    phase_currents_t cur = read_phase_currents();
    if (!isfinite(cur.ia) || !isfinite(cur.ib) || !isfinite(cur.ic))
    {
        return align_fail(ENCODER_ALIGN_ERR_OVERCURRENT);
    }

    float ia = fabsf(cur.ia);
    float ib = fabsf(cur.ib);
    float ic = fabsf(cur.ic);
    float peak = ia;
    if (ib > peak) { peak = ib; }
    if (ic > peak) { peak = ic; }

    if (peak > s_state.max_phase_current_a)
    {
        s_state.max_phase_current_a = peak;
    }
    if (peak > ENCODER_ALIGN_MAX_CURR_A)
    {
        return align_fail(ENCODER_ALIGN_ERR_OVERCURRENT);
    }

    if (!encoder_update())
    {
        return align_fail(ENCODER_ALIGN_ERR_ENCODER);
    }

    if (vbus_out != NULL)
    {
        *vbus_out = vbus;
    }
    if (mech_out != NULL)
    {
        *mech_out = encoder_get_state().mech_angle;
    }
    return true;
}

bool encoder_align(void)
{
    const float sweep_elec = ENCODER_ALIGN_SWEEP_ELEC_REVS * ENCODER_TWO_PI;
    float vbus = 0.0f;
    float mech_now = 0.0f;

    pwm_outputs_off();
    s_state = (encoder_align_state_t){0};

    if (!drv8301_is_ready() || !current_sense_is_calibrated())
    {
        return align_fail(ENCODER_ALIGN_ERR_NOT_READY);
    }

    if (!align_safety_check(&vbus, &mech_now))
    {
        return false;
    }

    /* 1. Enable PWM and ramp Vd up smoothly at electrical angle 0 */
    pwm_outputs_on();

    for (uint32_t i = 1U; i <= ALIGN_RAMP_STEPS; i++)
    {
        if (!align_safety_check(&vbus, &mech_now))
        {
            return false;
        }
        float vd = ENCODER_ALIGN_VD_V * ((float)i / (float)ALIGN_RAMP_STEPS);
        apply_dq_voltage(vd, 0.0f, 0.0f, vbus);
        HAL_Delay(ALIGN_RAMP_DELAY_MS);
    }

    /* Hold at electrical angle 0 so rotor settles */
    for (uint32_t i = 0U; i < ALIGN_HOLD_ZERO_STEPS; i++)
    {
        if (!align_safety_check(&vbus, &mech_now))
        {
            return false;
        }
        apply_dq_voltage(ENCODER_ALIGN_VD_V, 0.0f, 0.0f, vbus);
        HAL_Delay(ALIGN_HOLD_DELAY_MS);
    }

    /* 2. Forward sweep 0 -> sweep_elec: unwrap mech angle & accumulate offset */
    float mech_prev = mech_now;
    float delta_mech_fwd = 0.0f;
    float sum_sin_pos = 0.0f;
    float sum_cos_pos = 0.0f;
    float sum_sin_neg = 0.0f;
    float sum_cos_neg = 0.0f;

    for (uint32_t i = 1U; i <= ALIGN_SWEEP_STEPS; i++)
    {
        float theta_cmd = sweep_elec * ((float)i / (float)ALIGN_SWEEP_STEPS);
        apply_dq_voltage(ENCODER_ALIGN_VD_V, 0.0f, theta_cmd, vbus);
        HAL_Delay(ALIGN_SWEEP_DELAY_MS);

        if (!align_safety_check(&vbus, &mech_now))
        {
            return false;
        }

        delta_mech_fwd += wrap_pi(mech_now - mech_prev);
        mech_prev = mech_now;

        float off_pos = (float)MOTOR_POLE_PAIRS * mech_now - theta_cmd;
        float off_neg = -(float)MOTOR_POLE_PAIRS * mech_now - theta_cmd;
        sum_sin_pos += sinf(off_pos);
        sum_cos_pos += cosf(off_pos);
        sum_sin_neg += sinf(off_neg);
        sum_cos_neg += cosf(off_neg);
    }

    /* Brief settle at sweep_elec so pole-pair measurement includes settling */
    for (uint32_t i = 0U; i < ALIGN_HOLD_END_STEPS; i++)
    {
        apply_dq_voltage(ENCODER_ALIGN_VD_V, 0.0f, sweep_elec, vbus);
        HAL_Delay(ALIGN_HOLD_DELAY_MS);

        if (!align_safety_check(&vbus, &mech_now))
        {
            return false;
        }
        delta_mech_fwd += wrap_pi(mech_now - mech_prev);
        mech_prev = mech_now;
    }

    s_state.delta_mech_fwd = delta_mech_fwd;

    /* 3. Determine encoder direction and verify pole pairs */
    if (fabsf(delta_mech_fwd) < ALIGN_MIN_DELTA_MECH)
    {
        return align_fail(ENCODER_ALIGN_ERR_NO_MOVEMENT);
    }

    int8_t dir = (delta_mech_fwd > 0.0f) ? 1 : -1;
    float measured_pp = sweep_elec / fabsf(delta_mech_fwd);
    s_state.dir = dir;
    s_state.measured_pole_pairs = measured_pp;

    if (fabsf(measured_pp - (float)MOTOR_POLE_PAIRS) > ENCODER_ALIGN_PP_TOLERANCE)
    {
        return align_fail(ENCODER_ALIGN_ERR_POLE_PAIRS);
    }

    float sum_sin = (dir > 0) ? sum_sin_pos : sum_sin_neg;
    float sum_cos = (dir > 0) ? sum_cos_pos : sum_cos_neg;

    /* 4. Backward sweep sweep_elec -> 0 to cancel friction/cogging lag */
    for (uint32_t i = 1U; i <= ALIGN_SWEEP_STEPS; i++)
    {
        float theta_cmd = sweep_elec * (1.0f - ((float)i / (float)ALIGN_SWEEP_STEPS));
        apply_dq_voltage(ENCODER_ALIGN_VD_V, 0.0f, theta_cmd, vbus);
        HAL_Delay(ALIGN_SWEEP_DELAY_MS);

        if (!align_safety_check(&vbus, &mech_now))
        {
            return false;
        }

        float off = (float)dir * (float)MOTOR_POLE_PAIRS * mech_now - theta_cmd;
        sum_sin += sinf(off);
        sum_cos += cosf(off);
    }

    /* 5. Store calibration and turn PWM outputs OFF */
    float elec_offset = atan2f(sum_sin, sum_cos);
    if (!isfinite(elec_offset))
    {
        return align_fail(ENCODER_ALIGN_ERR_ENCODER);
    }

    encoder_set_calibration(dir, elec_offset);
    pwm_outputs_off();

    s_state.elec_offset = encoder_get_state().elec_offset;
    s_state.status = ENCODER_ALIGN_OK;
    s_state.aligned = true;
    return true;
}

bool encoder_align_is_done(void)
{
    return s_state.aligned;
}

encoder_align_state_t encoder_align_get_state(void)
{
    return s_state;
}
