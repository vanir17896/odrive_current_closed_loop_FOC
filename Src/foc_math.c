#include "foc_math.h"
#include "math.h"

static float clamp01(float val)
{
    if(val > 1.0f)
    {
        return 1.0f;
    }
    if (val < 0.0f)
    {
        return 0.0f;
    }
    return val;
}



ab_frame_t clarke(float ia, float ib)
{
    ab_frame_t ab;
    ab.alpha = ia;
    ab.beta = (ia + 2.0f * ib) * FOC_ONE_BY_SQRT3;
    return ab;
}

dq_frame_t park(ab_frame_t ab, float sin_theta, float cos_theta)
{
    dq_frame_t dq;
    dq.d = ab.alpha * cos_theta + ab.beta * sin_theta;
    dq.q = -ab.alpha * sin_theta + ab.beta * cos_theta;
    return dq;
}

bool limit_voltage(dq_frame_t *vdq, float vbus)
{
    if(vbus <= 0.1f)
    {
        vdq->d = 0.0f;
        vdq->q = 0.0f;
        return true;
    }

    float v_max = vbus * FOC_ONE_BY_SQRT3 * FOC_MODULATION_MAX;
    float mag_sq = vdq->d * vdq->d + vdq->q * vdq->q;

    if(mag_sq > (v_max * v_max))
    {
        float scale = v_max / sqrtf(mag_sq);
        vdq->d *= scale;
        vdq->q *= scale;
        return true;
    }
    return false;
}

ab_frame_t inverse_pard(dq_frame_t dq, float sin_theta, float cos_theta)
{
    ab_frame_t ab;
    ab.alpha = dq.d * cos_theta - dq.q * sin_theta;
    ab.beta = dq.d * sin_theta + dq.q * cos_theta;
    return ab;
}


pwm_duty_t svpwm(ab_frame_t vab, float vbus)
{
    pwm_duty_t duty = {0.5f, 0.5f, 0.5f};

    if (vbus <= 0.1f)
    {
        return duty;
    }

    /* Inverse Clarke to 3-phase voltages */
    float va = vab.alpha;
    float vb = -0.5f * vab.alpha + FOC_SQRT3_BY_2 * vab.beta;
    float vc = -0.5f * vab.alpha - FOC_SQRT3_BY_2 * vab.beta;

    /* Find min and max for zero-sequence injection */
    float v_min = va;
    if (vb < v_min) { v_min = vb; }
    if (vc < v_min) { v_min = vc; }

    float v_max = va;
    if (vb > v_max) { v_max = vb; }
    if (vc > v_max) { v_max = vc; }

    float v_offset = 0.5f * (v_min + v_max);
    float inv_vbus = 1.0f / vbus;

    /* Center duty around 0.5 */
    duty.a = clamp01(0.5f + (va - v_offset) * inv_vbus);
    duty.b = clamp01(0.5f + (vb - v_offset) * inv_vbus);
    duty.c = clamp01(0.5f + (vc - v_offset) * inv_vbus);
    return duty;
}