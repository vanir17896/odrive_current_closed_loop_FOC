#ifndef __ENCODER_ALIGN_H__
#define __ENCODER_ALIGN_H__

#include <stdbool.h>
#include <stdint.h>
#include "power_config.h"

/* Alignment tuning & safety limits (A2212 1000KV on ODrive v3.6) */
#define ENCODER_ALIGN_VD_V              0.35f
#define ENCODER_ALIGN_SWEEP_ELEC_REVS   2.0f
#define ENCODER_ALIGN_VBUS_MIN_V        POWER_VBUS_MIN_V
#define ENCODER_ALIGN_VBUS_MAX_V        POWER_VBUS_MAX_V
#define ENCODER_ALIGN_MAX_CURR_A        5.0f
#define ENCODER_ALIGN_PP_TOLERANCE      0.5f

typedef enum
{
    ENCODER_ALIGN_IDLE = 0,
    ENCODER_ALIGN_OK,
    ENCODER_ALIGN_ERR_NOT_READY,
    ENCODER_ALIGN_ERR_DRV_FAULT,
    ENCODER_ALIGN_ERR_VBUS,
    ENCODER_ALIGN_ERR_OVERCURRENT,
    ENCODER_ALIGN_ERR_ENCODER,
    ENCODER_ALIGN_ERR_NO_MOVEMENT,
    ENCODER_ALIGN_ERR_POLE_PAIRS,
    ENCODER_ALIGN_ERR_BRAKE
} encoder_align_status_t;

typedef struct
{
    encoder_align_status_t status;
    int8_t dir;
    float elec_offset;
    float measured_pole_pairs;
    float delta_mech_fwd;
    float max_phase_current_a;
    bool aligned;
} encoder_align_state_t;

/*
 * Run full encoder alignment:
 *  - Verify DRV8301, current sense calibration, Vbus, nFAULT, and AS5047P
 *  - Enable PWM, ramp Vd, lock at electrical angle 0
 *  - Sweep forward/backward to find direction, check pole pairs,
 *    and compute friction-cancelled electrical zero offset
 *  - Store calibration via encoder_set_calibration() and turn PWM OFF
 */
bool encoder_align(void);

bool encoder_align_is_done(void);

encoder_align_state_t encoder_align_get_state(void);

#endif
