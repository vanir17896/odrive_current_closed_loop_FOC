#ifndef __ENCODER_H__
#define __ENCODER_H__




#include <stdint.h>
#include <stdbool.h>

#define ENCODER_CPR         16384U // 14bit
#define ENCODER_TWO_PI      6.28318530718f
#define MOTOR_POLE_PAIRS    7U //A2212 1000KV

#define ENCODER_PLL_BW_RAD_S           200.0f /* Bandwidth PLL (Rad/s) */

typedef struct 
{
    uint16_t raw_angle;
    float mech_angle;          //rad
    float elec_angle;       //rad
    int8_t dir;             // -1 / +1
    float elec_offset;
    uint32_t error_count;
    bool valid;
}encoder_state_t;


/* Init CS pin - GPIO 4 on Odrive */
bool encoder_init(void);

/* read new angle from AS5047P ; return true if frame is valid */
bool encoder_update(void);

// [0..2pi) rad
float get_electrical_angle(void);

/* save dir -1/+1 and electrical zero offset after align */
void encoder_set_calibration(int8_t dir, float elec_offset);


bool encoder_is_valid(void);

encoder_state_t encoder_get_state(void);



void encoder_pll_reset(void);

void encoder_pll_update(float ts);

float encoder_get_pos_rad(void); // pos: rad

float encoder_get_vel_rad_s(void); // vel: rad/s

#endif
