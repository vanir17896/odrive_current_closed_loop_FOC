
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * This notice applies to any and all portions of this file
  * that are not between comment pairs USER CODE BEGIN and
  * USER CODE END. Other portions of this file, whether
  * inserted by the user or by software development tools
  * are owned by their respective copyright owners.
  *
  * Copyright (c) 2026 STMicroelectronics International N.V.
  * All rights reserved.
  *
  * Redistribution and use in source and binary forms, with or without
  * modification, are permitted, provided that the following conditions are met:
  *
  * 1. Redistribution of source code must retain the above copyright notice,
  *    this list of conditions and the following disclaimer.
  * 2. Redistributions in binary form must reproduce the above copyright notice,
  *    this list of conditions and the following disclaimer in the documentation
  *    and/or other materials provided with the distribution.
  * 3. Neither the name of STMicroelectronics nor the names of other
  *    contributors to this software may be used to endorse or promote products
  *    derived from this software without specific written permission.
  * 4. This software, including modifications and/or derivative works of this
  *    software, must execute solely and exclusively on microcontroller or
  *    microprocessor devices manufactured by or for STMicroelectronics.
  * 5. Redistribution and use of this software other than as permitted under
  *    this license is void and will automatically terminate your rights under
  *    this license.
  *
  * THIS SOFTWARE IS PROVIDED BY STMICROELECTRONICS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS, IMPLIED OR STATUTORY WARRANTIES, INCLUDING, BUT NOT
  * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
  * PARTICULAR PURPOSE AND NON-INFRINGEMENT OF THIRD PARTY INTELLECTUAL PROPERTY
  * RIGHTS ARE DISCLAIMED TO THE FULLEST EXTENT PERMITTED BY LAW. IN NO EVENT
  * SHALL STMICROELECTRONICS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
  * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
  * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
  * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
  * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
  * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
  * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "adc.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "drv8301.h"
#include "pwm.h"
#include "current_sense.h"
#include "pi_controller.h" 
#include "encoder.h"
#include "foc_math.h"
#include "brake_resistor.h"
#include "math.h"
/* Keep 1: locks motor OFF during both diagnostic and resistor load tests. */
#define BRAKE_DIAGNOSTIC_TEST 1U
#define BRAKE_LOAD_TEST       1U
#define BRAKE_TEST_WAIT_MS    15000U
#define BRAKE_TEST_DUMP_MS    1000U

#if BRAKE_LOAD_TEST && !BRAKE_DIAGNOSTIC_TEST
#error "Brake load test requires motor diagnostic lockout"
#endif
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

//test drv8301.h
volatile bool g_drv_ok = false;
volatile drv8301_faults_t g_drv_faults = {0};

//test pwm.h
volatile uint32_t g_pwm_cnt = 0;
volatile bool g_pwm_moe_after_sampling = true;  // mong doi: false
volatile bool g_pwm_moe_after_on = false;       // mong doi: true


//test current_sense.h
volatile bool g_adc_ok = false;
volatile bool g_cal_ok = false;
volatile uint32_t g_sample_hz = 0;
volatile current_sense_state_t g_cs = {0};

volatile float g_vbus = 0;
volatile phase_currents_t g_cur = {0};

// pi_controller.h
static pi_ctrl_t g_pi_d;
static pi_ctrl_t g_pi_q;


// test encoder.h
volatile bool g_enc_ok = false;
volatile encoder_state_t g_enc = {0};




//test open loop
volatile bool g_motor_on = false;
volatile bool g_openloop_spin = true;
volatile float g_openloop_vd = 0.35f;
volatile float g_openloop_theta = 0.0f;
volatile pwm_duty_t g_duty = {0};


// Brake diagnostics and one-shot resistor test (motor always OFF).
volatile bool g_brake_init_ok = false;
volatile brake_resistor_state_t g_brake = {0};
volatile uint32_t g_brake_ccr3 = 0U;
volatile uint32_t g_brake_ccr4 = 0U;
volatile uint32_t g_brake_adc_samples = 0U;
volatile bool g_brake_timer_ok = false;
volatile bool g_brake_pins_low = false;

/* Set request=1 in GDB at 12 V, then continue. Never halt during the test.
 * result: 0 idle, 1 waiting, 2 dumping, 3 completed, 4 timeout,
 *         5 fault/driver unavailable, 6 request rejected, 7 cancelled.
 */
volatile bool g_brake_test_request = false;
volatile bool g_brake_test_cancel = false;
volatile bool g_brake_test_active = false;
volatile uint32_t g_brake_test_result = 0U;
volatile float g_brake_test_peak_duty = 0.0f;
volatile float g_brake_test_peak_power_w = 0.0f;
volatile uint32_t g_brake_test_dump_ms = 0U;
volatile uint32_t g_brake_test_ccr3 = 0U;
volatile uint32_t g_brake_test_ccr4 = 0U;

#if BRAKE_LOAD_TEST
static uint32_t s_brake_test_start_ms;
static uint32_t s_brake_dump_start_ms;
static bool s_brake_dump_started;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/
static void current_pi_init(void);
static void motor_outputs_off(void);
static bool motor_outputs_on(void);

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static void current_pi_init(void)
{
    /* Safe starting gains; tune with motor R and L later */
    const float kp = 0.1f;
    const float ki = 20.0f;
    const float v_limit = 6.0f;

    pi_init(&g_pi_d, kp, ki, PWM_CURRENT_LOOP_TS, -v_limit, v_limit);
    pi_init(&g_pi_q, kp, ki, PWM_CURRENT_LOOP_TS, -v_limit, v_limit);
}

static void motor_outputs_off(void)
{
    pwm_outputs_off();
    pi_reset(&g_pi_d);
    pi_reset(&g_pi_q);
}

static bool motor_outputs_on(void)
{
    bool nfault_ok = (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET);

    if (!drv8301_is_ready() || !nfault_ok || !current_sense_is_calibrated())
    {
        motor_outputs_off();
        return false;
    }

    pi_reset(&g_pi_d);
    pi_reset(&g_pi_q);
    pwm_outputs_on();
    return true;
}
#if BRAKE_LOAD_TEST
/* Startup SPI validation + EN_GATE are a readiness proxy, not a GVDD measurement.
 * nFAULT low cancels this bench test conservatively, regardless of fault cause.
 */
static bool brake_test_driver_ready(void)
{
    return drv8301_is_ready() &&
        (HAL_GPIO_ReadPin(EN_GATE_GPIO_Port, EN_GATE_Pin) == GPIO_PIN_SET) &&
        (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET);
}

static void brake_test_stop(uint32_t result)
{
    brake_resistor_disable();
    g_brake_test_active = false;
    g_brake_test_result = result;
}

/* Main-context command handling, serialized against the ADC callback. */
static void brake_test_commands(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();

    if(g_brake_test_cancel)
    {
        g_brake_test_cancel = false;
        g_brake_test_request = false;
        brake_test_stop(7U);
    }
    else if(g_brake_test_request)
    {
        g_brake_test_request = false;
        if(!g_brake_test_active)
        {
            float vbus = read_vbus();
            if(g_brake_init_ok && g_adc_ok && g_cal_ok &&
                vbus >= 11.5f && vbus <= 12.5f &&
                brake_resistor_enable(vbus, brake_test_driver_ready()))
            {
                s_brake_test_start_ms = HAL_GetTick();
                s_brake_dump_started = false;
                g_brake_test_peak_duty = 0.0f;
                g_brake_test_peak_power_w = 0.0f;
                g_brake_test_dump_ms = 0U;
                g_brake_test_ccr3 = 0U;
                g_brake_test_ccr4 = 0U;
                g_brake_test_result = 1U;
                g_brake_test_active = true;
            }
            else
            {
                g_brake_test_result = 6U;
            }
        }
    }
    __set_PRIMASK(mask);
}

/* Called once per fresh Vbus sample, including when the motor is OFF. */
static void brake_test_on_sample(void)
{
    uint32_t now = HAL_GetTick();
    if(g_brake_test_active)
    {
        if((now - s_brake_test_start_ms) >= BRAKE_TEST_WAIT_MS)
        {
            brake_test_stop(4U);
        }
        else if(s_brake_dump_started &&
            (now - s_brake_dump_start_ms) >= BRAKE_TEST_DUMP_MS)
        {
            g_brake_test_dump_ms = now - s_brake_dump_start_ms;
            brake_test_stop(3U);
        }
        else
        {
            (void)brake_resistor_update(read_vbus(), brake_test_driver_ready());
            brake_resistor_state_t state = brake_resistor_get_state();
            if(state.faults != BR_FAULT_NONE)
            {
                brake_test_stop(5U);
            }
            else if(state.duty > 0.0f)
            {
                if(!s_brake_dump_started)
                {
                    s_brake_dump_started = true;
                    s_brake_dump_start_ms = now;
                }
                g_brake_test_result = 2U;
                g_brake_test_dump_ms = now - s_brake_dump_start_ms;
                g_brake_test_ccr3 = TIM2->CCR3;
                g_brake_test_ccr4 = TIM2->CCR4;
                if(state.duty > g_brake_test_peak_duty)
                {
                    g_brake_test_peak_duty = state.duty;
                }
                if(state.estimated_power_w > g_brake_test_peak_power_w)
                {
                    g_brake_test_peak_power_w = state.estimated_power_w;
                }
            }
        }
    }
    else
    {
        /* Disabled update only records Vbus; it cannot enable outputs. */
        (void)brake_resistor_update(read_vbus(), false);
    }
}
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  *
  * @retval None
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration----------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CAN1_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_SPI3_Init();
  MX_ADC3_Init();
  MX_TIM2_Init();
  MX_UART4_Init();
  // MX_TIM5_Init();
  MX_TIM13_Init();
  /* USER CODE BEGIN 2 */
  pwm_init();
  current_pi_init();

#if BRAKE_DIAGNOSTIC_TEST
  /* Bench test only: 0.47 ohm +/-5%, <=5 W estimated, <=1 s per request.
   * 30 A is a software cutoff, NOT a certified hardware current rating.
   * Raise PSU only to 13.3 V; above ~13.4 V the pulse-current check blocks output.
   * No claim about continuous resistor power or motor regenerative braking.
   */
  const brake_resistor_config_t brake_cfg =
  {
      .off_v = 12.6f,
      .on_v = 13.2f,
      .full_v = 13.8f,
      .undervoltage_v = 8.0f,
      .overvoltage_v = 15.0f,
      .resistance_min_ohm = 0.47f * 0.95f,
      .power_limit_w = 5.0f,
#if BRAKE_LOAD_TEST
      .pulse_current_limit_a = 30.0f,
#else
      .pulse_current_limit_a = 1.0f,
#endif
      .duty_limit = 0.10f
  };
  g_brake_init_ok = brake_resistor_init(&brake_cfg);
  motor_outputs_off();
  g_motor_on = false;
#endif

  g_enc_ok = encoder_init();

  g_drv_ok = drv8301_init();
  if(g_drv_ok)
  {
    g_adc_ok = adc_start();
    pwm_sampling_start();
    g_cal_ok = current_offset_calibrate();
  }

  if(!BRAKE_DIAGNOSTIC_TEST && g_drv_ok && g_adc_ok && g_cal_ok && g_enc_ok)
  {
    g_motor_on = motor_outputs_on();
  }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
#if BRAKE_DIAGNOSTIC_TEST
    /* Never let a debugger write to g_motor_on energize the motor in this test. */
    motor_outputs_off();
    g_motor_on = false;
#if BRAKE_LOAD_TEST
    brake_test_commands();
    /* Main-loop backup shutdown if ADC samples stop arriving. */
    if(g_brake_test_active)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        uint32_t now = HAL_GetTick();
        if((now - s_brake_test_start_ms) >= BRAKE_TEST_WAIT_MS ||
            (s_brake_dump_started && (now - s_brake_dump_start_ms) >= BRAKE_TEST_DUMP_MS))
        {
            brake_test_stop(4U);
        }
        __set_PRIMASK(mask);
    }
#endif
    g_brake = brake_resistor_get_state();
    g_brake_ccr3 = TIM2->CCR3;
    g_brake_ccr4 = TIM2->CCR4;
    g_brake_timer_ok = g_brake_init_ok &&
        ((TIM2->CR1 & TIM_CR1_CEN) != 0U) &&
        (TIM2->ARR == TIM_APB1_PERIOD_CLOCKS) &&
        (g_brake_ccr3 == 0U) &&
        (g_brake_ccr4 == (TIM_APB1_PERIOD_CLOCKS + 1U));
    g_brake_pins_low =
        (HAL_GPIO_ReadPin(AUX_L_GPIO_Port, AUX_L_Pin) == GPIO_PIN_RESET) &&
        (HAL_GPIO_ReadPin(AUX_H_GPIO_Port, AUX_H_Pin) == GPIO_PIN_RESET);
#endif
    g_vbus = read_vbus();
    g_cur = read_phase_currents();
    (void)encoder_update();
    g_enc = encoder_get_state();
  
    if(HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET)
    {
      motor_outputs_off();
      g_motor_on = false;

    }

    if(!BRAKE_DIAGNOSTIC_TEST && g_motor_on)
    {
      dq_frame_t vdq = {g_openloop_vd, 0.0f};
      limit_voltage(&vdq, g_vbus);
      ab_frame_t vab = inverse_park(vdq, sinf(g_openloop_theta), cosf(g_openloop_theta));
      pwm_duty_t d = svpwm(vab, g_vbus);
      g_duty = d;
      pwm_write(d.a, d.b, d.c);

      if(g_openloop_spin)
      {
        g_openloop_theta += 0.1f;
        if(g_openloop_theta >= ENCODER_TWO_PI)
        {
          g_openloop_theta  -= ENCODER_TWO_PI;
        }
      }
    }
    else
    {
      motor_outputs_off();
    }
    HAL_Delay(10);
  }
  /* USER CODE END 3 */

}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{

  RCC_OscInitTypeDef RCC_OscInitStruct;
  RCC_ClkInitTypeDef RCC_ClkInitStruct;

    /**Configure the main internal regulator output voltage
    */
  __HAL_RCC_PWR_CLK_ENABLE();

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Configure the Systick interrupt time
    */
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000);

    /**Configure the Systick
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 15, 0);
}

/* USER CODE BEGIN 4 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if(current_sense_on_adc_irq(hadc))
  {
#if BRAKE_DIAGNOSTIC_TEST
    g_brake_adc_samples++;
#if BRAKE_LOAD_TEST
    brake_test_on_sample();
#else
    (void)brake_resistor_update(read_vbus(), false);
#endif
    pwm_outputs_off();
    g_motor_on = false;
#endif
  }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @param  file: The file name as string.
  * @param  line: The line in file as a number.
  * @retval None
  */
void _Error_Handler(char *file, int line)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while(1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t* file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
