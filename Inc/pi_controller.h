#ifndef __PI_CONTROLLER_H__
#define __PI_CONTROLLER_H__


typedef struct 
{
    float kp;
    float ki;
    float ts; // sampling period between pi_update
    float integrator;
    float out_min;
    float out_max;

}pi_ctrl_t;

/* Set PI gains, sample time, limits, clear integrator */
void pi_init(pi_ctrl_t *pi, float kp, float ki, float ts, float out_min, float out_max);

/* clear integrator --> 0 */
void pi_reset(pi_ctrl_t *pi);

/* Update output limits */
void pi_set_limits(pi_ctrl_t *pi, float out_min, float out_max);

/* Run one PI step with clamp and anti-windup */
float pi_update(pi_ctrl_t *pi, float error);



#endif 
