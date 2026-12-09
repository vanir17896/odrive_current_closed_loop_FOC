#include "pi_controller.h"

static float clampf(float val, float min_val, float max_val)
{
    if(val > max_val)
    {
        return max_val;
    }
    if(val < min_val)
    {
        return min_val;
    }


    return val;
}


void pi_init(pi_ctrl_t *pi, float kp, float ki, float ts, float out_min, float out_max)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->ts = ts;
    pi->out_min = out_min;
    pi->out_max = out_max;
    pi->integrator = 0.0f; 
}


void pi_reset(pi_ctrl_t *pi)
{
    pi->integrator = 0.0f;
}

void pi_set_limits(pi_ctrl_t *pi, float out_min, float out_max)
{
    pi -> out_min = out_min;
    pi -> out_max = out_max;
    pi->integrator = clampf(pi->integrator, out_min, out_max);
}

float pi_update(pi_ctrl_t *pi, float error)
{
    float p_term = pi->kp * error;
    float out_raw = p_term + pi->integrator;
    float out_clamped = clampf(out_raw, pi->out_min, pi->out_max);

    int saturated_high = (out_raw > pi->out_max) && (error > 0.0f);
    int saturated_low  = (out_raw <  pi->out_min) && (error < 0.0f);

    if(!saturated_high && !saturated_low)
    {
        pi->integrator += pi->ki + pi->ts * error;
        pi->integrator = clampf(pi->integrator, pi->out_min, pi->out_max);
    }

    return out_clamped;
}






















