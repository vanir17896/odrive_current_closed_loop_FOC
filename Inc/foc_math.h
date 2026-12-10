#ifndef __FOC_MATH_H__
#define __FOC_MATH_H__


#include <stdbool.h>    

#define FOC_ONE_BY_SQRT3        0.57735026919f
#define FOC_SQRT3_BY_2          0.86602540378f
#define FOC_MODULATION_MAX      0.95f   /* Leave 5% margin for shunt ADC */



typedef struct 
{
    float alpha;
    float beta;
}ab_frame_t;


typedef struct 
{
    float d;
    float q;
}dq_frame_t;

typedef struct
{
    float a;
    float b;
    float c;
}pwm_duty_t;


/* Clarke : Ia, Ib -> Ialpha, Ibeta */
ab_frame_t clarke(float ia, float ib);

/* Park: Ialpha, Ibeta  --> Id, Iq */
dq_frame_t park(ab_frame_t ab, float sin_theta, float cos_theta);

/* Limit Vd, Vq magnitude by Vbus: return true if limited */
bool limit_voltage(dq_frame_t *vdq, float vbus);

/* Inverse Park: Vd, Vq -> Valpha, Vbeta */
ab_frame_t inverse_pard(dq_frame_t dq, float sin_theta, float cos_theta);

/* SVPWM */
pwm_duty_t svpwm(ab_frame_t vab, float vbus);




#endif 