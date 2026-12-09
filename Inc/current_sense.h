#ifndef __CURRENT_SENSE_H__
#define __CURRENT_SENSE_H__


#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"


/*
 * Offset calibration settings
 */
#define CURRENT_OFFSET_SAMPLES          512U    // average when I = 0A to calib, with 8Khz: 512 samples = 64ms
#define CURRENT_OFFSET_TIMEOUT_MS       500U   //max timeout 500ms
#define CURRENT_OFFSET_MIN_COUNTS       1800.0f // Vref / 2 = 1.64 ~~ 2048 counts
#define CURRENT_OFFSET_MAX_COUNTS       2300.0f

/* Odrive v3.6 56V hardware constants */
#define ADC_VREF_V              3.3f
#define ADC_FULL_SCALE          4096.0f
#define VBUS_DIVIDER_RATIO      19.0f   /* 56V board: (18k + 1k) / 1k */
#define SHUNT_RESISTANCE_OHM    0.0005f /* 0.5mOhm */
#define CURRENT_SENSE_SIGN      (-1.0f)


typedef struct
{
    float ia;
    float ib;
    float ic;
}phase_currents_t;


typedef struct
{
    uint16_t raw_ib;
    uint16_t raw_ic;
    uint16_t raw_vbus;
    float offset_ib;
    float offset_ic;
    uint32_t sample_count;
    bool calibrated;
}current_sense_state_t;


/* Start ADC1 = Vbus, ADC2 = Ib, ADC3 = Ic */
bool adc_start(void);

/* Call in ADC callback; return true when new Ib/Ic pair is ready */
bool current_sense_on_adc_irq(ADC_HandleTypeDef *hadc);

/* Average ADC2/ADC3 at 0A (MOE = 0) to find offset */
bool current_offset_calibrate(void);

bool current_sense_is_calibrated(void);

/* Get current raw data and offset for debug */
current_sense_state_t current_sense_get_state(void);



/* Convert raw_vbus ADC --> Voltage */
float read_vbus(void);

/* Convert raw Ib/Ic ADC to Amp and compute Ia = -Ib - Ic*/
phase_currents_t read_phase_currents(void);

#endif