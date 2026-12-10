from pathlib import Path
import runpy, tempfile, subprocess
root=Path(__file__).resolve().parents[1]
base=runpy.run_path(str(root / 'tests/test_brake_resistor.py'))
main=(root/'Src/main.c').read_text()
functions=main[main.index('/* Startup SPI validation'):main.index('#endif\n/* USER CODE END 0 */')]
variables=main[main.index('volatile bool g_brake_test_request'):main.index('/* USER CODE END PV */')]
extra=r'''
#define BRAKE_LOAD_TEST 1
#define BRAKE_TEST_WAIT_MS 15000U
#define BRAKE_TEST_DUMP_MS 1000U
#define GPIO_PIN_SET 1
#define EN_GATE_GPIO_Port 0
#define nFAULT_GPIO_Port 0
#define EN_GATE_Pin 1
#define nFAULT_Pin 2
static uint32_t tick;
static int pins=3;
static bool ready=true;
static bool g_brake_init_ok=true, g_adc_ok=true, g_cal_ok=true;
static float voltage=12.0f;
static uint32_t HAL_GetTick(void) { return tick; }
static int HAL_GPIO_ReadPin(int port,int pin) { (void)port; return (pins & pin) ? 1:0; }
static bool drv8301_is_ready(void) { return ready; }
static float read_vbus(void) { return voltage; }
'''
checks=r'''
int main(void) {
    setup(); /* Existing base setup primes the module; re-disable for command tests. */
    brake_resistor_disable();
    s_config.power_limit_w=5.0f;
    s_config.pulse_current_limit_a=30.0f;
    tick=0; voltage=12.0f;
    g_brake_test_request=true; brake_test_commands();
    assert(g_brake_test_active && g_brake_test_result==1);
    brake_test_on_sample(); brake_test_on_sample(); brake_test_on_sample();
    tick=100; voltage=13.3f; brake_test_on_sample();
    assert(g_brake_test_result==2 && s_state.duty>0);
    assert(g_brake_test_peak_power_w>4.9f && g_brake_test_peak_power_w<=5.001f);
    tick=500; g_brake_test_request=true; brake_test_commands();
    assert(s_brake_test_start_ms==0); /* Repeated requests cannot extend timeout. */
    tick=1100; brake_test_on_sample();
    assert(!g_brake_test_active && g_brake_test_result==3 && !s_state.enabled);
    assert(timer.CCR3==0 && timer.CCR4==4097);
    voltage=12; tick=2000; g_brake_test_request=true; brake_test_commands();
    tick=17000; brake_test_on_sample();
    assert(g_brake_test_result==4 && !s_state.enabled);
    tick=18000; g_brake_test_request=true; brake_test_commands();
    g_brake_test_cancel=true; brake_test_commands();
    assert(g_brake_test_result==7 && !s_state.enabled);
    g_cal_ok=false; g_brake_test_request=true; brake_test_commands();
    assert(g_brake_test_result==6 && !g_brake_test_active);
    g_cal_ok=true; g_brake_test_request=true; brake_test_commands();
    voltage=NAN; brake_test_on_sample();
    assert(g_brake_test_result==5 && !s_state.enabled);
    puts("PASS: main one-shot test start, 5W cap, 1s stop, wait timeout, cancel, rejection, Vbus fault");
}
'''
# Reuse the existing module fixture but replace its test main.
fixture=base['CHECK'].split('int main(void)')[0]
with tempfile.TemporaryDirectory(prefix='brake-main-test-') as directory:
    p=Path(directory)
    (p/'main.h').write_text('#pragma once\n'+base['MOCK'])
    (p/'tim.h').write_text('#include "main.h"\n')
    (p/'brake_resistor.c').write_text((root/'Src/brake_resistor.c').read_text())
    (p/'check.c').write_text(fixture+extra+variables+functions+checks)
    subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-I'+directory,'-I'+str(root/'Inc'),str(p/'check.c'),'-lm','-o',str(p/'check')],check=True)
    subprocess.run([str(p/'check')],check=True)
