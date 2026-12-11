"""Host integration tests of real FOC/brake sources, with peripheral mocks.

Does not validate real gate timing, supply behavior or resistor temperature.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HAL = r'''
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t CR1, PSC, ARR, CCMR2, CCER, CCR3, CCR4, EGR, CNT, SR; } Timer;
extern Timer timer;
#define TIM2 (&timer)
typedef struct { Timer *Instance; } TIM_HandleTypeDef;
typedef struct { void *Instance; } ADC_HandleTypeDef;
extern uint32_t interrupt_mask;
extern bool nfault_high;
#define __get_PRIMASK() interrupt_mask
#define __disable_irq() (interrupt_mask = 1U)
#define __set_PRIMASK(x) (interrupt_mask = (x))
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define nFAULT_GPIO_Port NULL
#define nFAULT_Pin 1U
#define HAL_GPIO_ReadPin(port,pin) ((void)(port), (void)(pin), nfault_high)
#define TIM_1_8_CLOCK_HZ 168000000U
#define TIM_1_8_PERIOD_CLOCKS 3500U
#define TIM_1_8_RCR 2U
#define TIM_APB1_PERIOD_CLOCKS 4096U
#define TIM_APB1_DEADTIME_CLOCKS 40U
#define TIM_CR1_CEN 1U
#define TIM_CR1_UDIS 2U
#define TIM_CR1_CMS 96U
#define TIM_COUNTERMODE_CENTERALIGNED3 96U
#define TIM_CR1_ARPE 128U
#define TIM_CCMR2_OC3PE 8U
#define TIM_CCMR2_OC4PE 2048U
#define TIM_CCMR2_OC3M 112U
#define TIM_CCMR2_OC4M 28672U
#define TIM_OCMODE_PWM2 112U
#define TIM_CCER_CC3E 256U
#define TIM_CCER_CC3P 512U
#define TIM_CCER_CC4E 4096U
#define TIM_CCER_CC4P 8192U
#define TIM_EGR_UG 1U
#define TIM_FLAG_UPDATE 1U
#define SET_BIT(r,b) ((r) |= (b))
#define CLEAR_BIT(r,b) ((r) &= ~(b))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
void HAL_Delay(uint32_t ms);
'''
CHECK = r'''
#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "motor_foc.h"
#include "brake_resistor.h"
#include "current_sense.h"
#include "encoder.h"
#include "encoder_align.h"

Timer timer = {.CR1=96U, .ARR=4096U, .CCMR2=112U|(112U<<8), .CCER=512U};
TIM_HandleTypeDef htim2 = {&timer};
uint32_t interrupt_mask;
bool nfault_high = true;
static bool supply_ready = true, fresh = true, pwm_enabled;
static bool encoder_ok = true;
static float vbus = 12.0f;
static unsigned encoder_reads;
static ADC_HandleTypeDef adc;

bool current_sense_on_adc_irq(ADC_HandleTypeDef *hadc) { (void)hadc; return fresh; }
bool current_sense_is_calibrated(void) { return true; }
float read_vbus(void) { return vbus; }
phase_currents_t read_phase_currents(void) { return (phase_currents_t){0}; }
bool drv8301_is_ready(void) { return true; }
bool drv8301_gate_supply_is_ready(void) { return supply_ready && nfault_high; }
#ifndef ALIGN_TEST
bool encoder_align_is_done(void) { return true; }
#endif
bool encoder_update(void) { encoder_reads++; return encoder_ok; }
float get_electrical_angle(void) { return 0.0f; }
encoder_state_t encoder_get_state(void) { return (encoder_state_t){0}; }
void encoder_set_calibration(int8_t dir, float offset) { (void)dir; (void)offset; }
void pwm_outputs_off(void) { pwm_enabled = false; }
void pwm_outputs_on(void) { pwm_enabled = true; }
void pwm_write(float a, float b, float c) { (void)a; (void)b; (void)c; }

static void sample(void) { motor_foc_on_adc_irq(&adc); }

void HAL_Delay(uint32_t ms) {
    (void)ms;
    /* Inject loss of gate supply while alignment is applying a voltage. */
    supply_ready = false;
    sample();
}

int main(void) {
    brake_resistor_config_t cfg = {
        .off_v=POWER_BRAKE_OFF_V, .on_v=POWER_BRAKE_ON_V,
        .full_v=POWER_BRAKE_FULL_V, .undervoltage_v=POWER_VBUS_MIN_V,
        .overvoltage_v=POWER_VBUS_MAX_V,
        .resistance_min_ohm=POWER_BRAKE_RESISTANCE_MIN_OHM,
        .power_limit_w=POWER_BRAKE_LIMIT_W,
        .pulse_current_limit_a=POWER_BRAKE_PULSE_LIMIT_A,
        .duty_limit=POWER_BRAKE_DUTY_LIMIT
    };

    assert(brake_resistor_init(&cfg));
    assert(brake_resistor_enable(vbus, true));
#ifdef ALIGN_TEST
    assert(!encoder_align());
    assert(encoder_align_get_state().status == ENCODER_ALIGN_ERR_BRAKE);
    assert(!pwm_enabled);
    sample(); sample(); sample();
    assert(brake_resistor_is_ready());
    assert(!encoder_align()); /* HAL_Delay injects a brake fault after PWM on. */
    assert(encoder_align_get_state().status == ENCODER_ALIGN_ERR_BRAKE);
    assert(!pwm_enabled);
    assert(brake_resistor_get_state().faults & BR_FAULT_GATE_SUPPLY);
    puts("PASS: real encoder alignment blocks until brake ready and aborts on brake fault");
#else
    sample(); sample();
    assert(!brake_resistor_is_ready());
    fresh = false;
    sample();
    assert(!brake_resistor_is_ready()); /* No priming on a rejected sample. */
    fresh = true;
    sample();
    assert(brake_resistor_is_ready());
    assert(encoder_reads == 0U); /* Main owns encoder SPI during alignment. */

    vbus = cfg.on_v;
    sample();
    assert(brake_resistor_get_state().duty > 0.0f); /* Dump before FOC init. */

    pwm_enabled = true; /* Simulate alignment voltage being applied. */
    supply_ready = false;
    sample();
    assert(!pwm_enabled);
    assert(!brake_resistor_is_ready());
    assert(encoder_reads == 0U);

    vbus = 12.0f;
    supply_ready = true;
    brake_resistor_disable();
    assert(brake_resistor_clear_faults(vbus, true));
    motor_foc_init();
    assert(!motor_foc_start()); /* An aligned motor still needs an armed brake. */
    assert(brake_resistor_enable(vbus, true));
    sample(); sample();
    assert(!motor_foc_start()); /* Bootstrap is not primed yet. */
    sample();
    assert(motor_foc_start());
    assert(pwm_enabled);
    motor_foc_set_iq_ref(0.2f);
    sample();
    assert(motor_foc_get_state().running);

    motor_foc_stop();
    vbus = cfg.on_v;
    sample();
    assert(!pwm_enabled);
    assert(brake_resistor_get_state().duty > 0.0f); /* Stop must keep dumping. */

    vbus = 12.0f;
    sample();
    assert(motor_foc_start());
    encoder_ok = false;
    sample();
    assert(!pwm_enabled);
    assert(motor_foc_get_state().faults & MOTOR_FOC_FAULT_ENCODER);
    vbus = cfg.on_v;
    sample();
    assert(brake_resistor_get_state().duty > 0.0f); /* FOC fault keeps dumping. */

    encoder_ok = true;
    vbus = 12.0f;
    sample();
    assert(motor_foc_clear_faults());
    assert(motor_foc_start());
    vbus = cfg.overvoltage_v;
    sample();
    assert(!pwm_enabled);
    assert(motor_foc_get_state().faults & MOTOR_FOC_FAULT_BRAKE);
    assert(brake_resistor_get_state().faults & BR_FAULT_OVERVOLTAGE);
    sample();
    assert(brake_resistor_get_state().duty > 0.0f); /* OV must keep dumping. */
    assert(brake_resistor_get_state().estimated_power_w <= cfg.power_limit_w);
    assert(!motor_foc_start());
    assert(encoder_reads > 0U);
    puts("PASS: brake priming, pre-FOC/align service, start interlock, stop/fault/OV dumping");
#endif
}
'''

with tempfile.TemporaryDirectory(prefix="foc-brake-test-") as directory:
    tmp = Path(directory)
    (tmp / "stm32f4xx_hal.h").write_text(HAL)
    (tmp / "main.h").write_text('#include "stm32f4xx_hal.h"\n')
    (tmp / "tim.h").write_text(
        '#include "stm32f4xx_hal.h"\nextern TIM_HandleTypeDef htim2;\n'
    )
    (tmp / "check.c").write_text(CHECK)
    sources = ["motor_foc.c", "brake_resistor.c", "pi_controller.c", "foc_math.c"]
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-I" + str(tmp), "-I" + str(ROOT / "Inc"), str(tmp / "check.c"),
        *(str(ROOT / "Src" / source) for source in sources),
        "-lm", "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DALIGN_TEST",
        "-I" + str(tmp), "-I" + str(ROOT / "Inc"), str(tmp / "check.c"),
        *(str(ROOT / "Src" / source) for source in sources),
        str(ROOT / "Src" / "encoder_align.c"),
        "-lm", "-o", str(tmp / "check-align"),
    ], check=True)
    subprocess.run([str(tmp / "check-align")], check=True)
