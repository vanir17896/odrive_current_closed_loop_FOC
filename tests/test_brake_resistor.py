"""Host logic tests. No claim about real gate timing or resistor temperature."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MOCK = r'''
#include <stdint.h>
typedef struct { uint32_t CR1, PSC, ARR, CCMR2, CCER, CCR3, CCR4, EGR, CNT, SR; } Timer;
extern Timer timer;
#define TIM2 (&timer)
typedef struct { Timer *Instance; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim2;
extern uint32_t interrupt_mask;
#define __get_PRIMASK() interrupt_mask
#define __disable_irq() (interrupt_mask = 1U)
#define __set_PRIMASK(x) (interrupt_mask = (x))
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
'''
CHECK = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "brake_resistor.c"
Timer timer;
TIM_HandleTypeDef htim2 = { &timer };
uint32_t interrupt_mask;
/* TEST VALUES ONLY, not approved limits for the physical hardware. */
static brake_resistor_config_t cfg = {12.6f,13.2f,13.8f,8.0f,15.0f,
                                     0.4465f,10.0f,40.0f,0.9f};
static void setup(void) {
    s_initialized=false;
    s_state=(brake_resistor_state_t){0};
    timer=(Timer){.CR1=96U,.ARR=4096U,.CCMR2=112U|(112U<<8),.CCER=512U};
    interrupt_mask=0U;
    assert(brake_resistor_init(&cfg));
    assert(timer.CCR3==0U && timer.CCR4==4097U);
    assert(!brake_resistor_init(&cfg));
    assert(brake_resistor_enable(12.0f,true));
    assert(!brake_resistor_update(12.0f,true));
    assert(!brake_resistor_update(12.0f,true));
    assert(brake_resistor_update(12.0f,true));
}
int main(void) {
    setup();
    for(unsigned i=0;i<10000;i++) {
        float v=12.0f+4.0f*(float)i/10000.0f;
        brake_resistor_update(v,true);
        assert(timer.CCR4>=timer.CCR3+40U);
        assert(timer.CCR4<=4097U);
        assert(s_state.estimated_power_w<=cfg.power_limit_w+0.001f);
    }
    assert(s_state.faults & BR_FAULT_OVERVOLTAGE);
    assert(s_state.duty>0.0f); /* OVP stops motor, dump remains operating. */
    assert(!brake_resistor_enable(12.0f,true));
    assert(!brake_resistor_clear_faults(12.0f,true));
    brake_resistor_disable();
    assert(brake_resistor_clear_faults(12.0f,true));
    assert(brake_resistor_enable(12.0f,true));
    setup();
    assert(!brake_resistor_update(NAN,true));
    assert(s_state.faults & BR_FAULT_VBUS);
    assert(!brake_resistor_update(12.0f,true));
    assert(s_state.duty==0.0f);
    setup();
    assert(!brake_resistor_update(INFINITY,true));
    setup();
    assert(!brake_resistor_update(7.0f,true));
    assert(s_state.faults & BR_FAULT_UNDERVOLTAGE);
    setup();
    assert(!brake_resistor_update(12.0f,false));
    assert(s_state.faults & BR_FAULT_GATE_SUPPLY);
    setup();
    assert(!brake_resistor_update(20.0f,true));
    assert(s_state.faults & BR_FAULT_PULSE_CURRENT);
    assert(s_state.duty==0.0f);
    interrupt_mask=1U;
    (void)brake_resistor_get_state();
    assert(interrupt_mask==1U);
    brake_resistor_disable();
    assert(interrupt_mask==1U);
    setup();
    SET_BIT(timer.CR1,TIM_CR1_UDIS);
    brake_resistor_update(13.5f,true);
    assert(timer.CR1 & TIM_CR1_UDIS);
    assert(!config_valid(NULL));
    cfg.power_limit_w=NAN;
    assert(!config_valid(&cfg));
    puts("PASS: 10000 voltage points, power cap/dead-time, bootstrap, latched faults, reset and interrupt state");
}
'''
with tempfile.TemporaryDirectory(prefix="brake-test-") as directory:
    tmp = Path(directory)
    (tmp / "main.h").write_text("#pragma once\n" + MOCK)
    (tmp / "tim.h").write_text('#include "main.h"\n')
    (tmp / "brake_resistor.c").write_text((ROOT / "Src/brake_resistor.c").read_text())
    (tmp / "check.c").write_text(CHECK)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(tmp), "-I" + str(ROOT / "Inc"),
                    str(tmp / "check.c"), "-lm", "-o", str(tmp / "check")], check=True)
    subprocess.run([str(tmp / "check")], check=True)
