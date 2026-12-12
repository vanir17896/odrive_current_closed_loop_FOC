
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
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "drv8301.h"
#include "pwm.h"
#include "current_sense.h"
#include "encoder.h"
#include "encoder_align.h"
#include "motor_foc.h"
#include "brake_resistor.h"
#include "power_config.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Startup results for debugger inspection. */
volatile bool g_enc_ok = false;
volatile bool g_drv_ok = false;
volatile bool g_adc_ok = false;
volatile bool g_cal_ok = false;
volatile bool g_align_ok = false;
volatile bool g_brake_ok = false;

/* Current-control commands: Id/Iq in amperes. */
volatile bool g_motor_cmd = false;
volatile float g_id_ref = 0.0f;
volatile float g_iq_ref = 0.0f;

/* FOC telemetry: running, faults, Vbus, angle, Id/Iq, Vd/Vq and duty. */
volatile motor_foc_state_t g_foc = {0};
volatile brake_resistor_state_t g_brake = {0};

static const brake_resistor_config_t s_brake_config = {
    .off_v = POWER_BRAKE_OFF_V,
    .on_v = POWER_BRAKE_ON_V,
    .full_v = POWER_BRAKE_FULL_V,
    .undervoltage_v = POWER_VBUS_MIN_V,
    .overvoltage_v = POWER_VBUS_MAX_V,
    .resistance_min_ohm = POWER_BRAKE_RESISTANCE_MIN_OHM,
    .power_limit_w = POWER_BRAKE_LIMIT_W,
    .pulse_current_limit_a = POWER_BRAKE_PULSE_LIMIT_A,
    .duty_limit = POWER_BRAKE_DUTY_LIMIT,
};


volatile uint8_t g_ctrl_mode = 0U;   /* 0 = CURRENT, 1 = SPEED */
volatile float g_vel_ref = 0.0f;     /* Tốc độ đặt (rad/s) */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static bool brake_start(void);

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static bool brake_start(void)
{
    if (!brake_resistor_enable(read_vbus(), drv8301_gate_supply_is_ready()))
    {
        return false;
    }

    /* ADC IRQ primes the bootstrap while motor PWM stays off. */
    uint32_t start_ms = HAL_GetTick();
    while ((HAL_GetTick() - start_ms) < 20U)
    {
        g_brake = brake_resistor_get_state();
        if (g_brake.faults != BR_FAULT_NONE)
        {
            return false;
        }
        if (brake_resistor_is_ready())
        {
            return true;
        }
        HAL_Delay(1U);
    }
    return false;
}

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
  MX_TIM1_Init();
  MX_SPI3_Init();
  MX_ADC3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  pwm_init();
  const bool brake_initialized = brake_resistor_init(&s_brake_config);

  g_enc_ok = encoder_init();
  g_drv_ok = drv8301_init();
  if (g_drv_ok)
  {
    g_adc_ok = adc_start();
    if (g_adc_ok)
    {
      pwm_sampling_start();
      g_cal_ok = current_offset_calibrate();
    }
  }

  pwm_outputs_off();
  if (brake_initialized && g_drv_ok && g_adc_ok && g_cal_ok)
  {
    g_brake_ok = brake_start();
  }

  /* Align only after the dump path is ready. ADC IRQ keeps it serviced. */
  if (g_enc_ok && g_brake_ok)
  {
    g_align_ok = encoder_align();
  }

  /* Owns the current PI controllers and the ADC-driven FOC loop. */
  motor_foc_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
    g_foc = motor_foc_get_state();
    g_brake = brake_resistor_get_state();

    if (g_motor_cmd && !g_foc.running)
    {
      if (!motor_foc_start())
      {
        g_motor_cmd = false;
      }
    }
    else if (!g_motor_cmd && g_foc.running)
    {
      motor_foc_stop();
    }

    if (g_foc.running)
    {
      motor_foc_mode_t mode = (g_ctrl_mode == 1U) ? MOTOR_FOC_MODE_SPEED : MOTOR_FOC_MODE_CURRENT;
      motor_foc_set_mode(mode);
      if (mode == MOTOR_FOC_MODE_SPEED)
      {
        motor_foc_set_vel_ref(g_vel_ref);
      }
      else
      {
        motor_foc_set_current_ref(g_id_ref, g_iq_ref);
      }
    }
  
    HAL_Delay(5);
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
    motor_foc_on_adc_irq(hadc);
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
