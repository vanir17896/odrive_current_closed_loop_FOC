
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
#include "encoder_align.h"
#include "foc_math.h"
#include "math.h"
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

// test encoder_align.h
volatile bool g_align_ok = false;
volatile encoder_align_state_t g_align = {0};




//test open loop
volatile bool g_motor_on = false;
volatile bool g_openloop_spin = true;
volatile float g_openloop_vd = 0.35f;
volatile float g_openloop_theta = 0.0f;
volatile pwm_duty_t g_duty = {0};



/* Test mode sau khi encoder_align() chạy xong:
 *  0 = OFF (xem kết quả align + xoay tay kiểm tra elec_angle)
 *  1 = Lock tĩnh (cấp Vd ở góc g_test_theta, so sánh với g_enc.elec_angle)
 *  2 = Quay bằng Vq dùng get_electrical_angle() (test +0.35f và -0.35f)
 */
volatile uint8_t g_test_mode = 0U;
volatile float g_test_vd = 0.35f;
volatile float g_test_vq = 0.35f;
volatile float g_test_theta = 0.0f;
volatile float g_test_angle_err = 0.0f;






/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/
static void current_pi_init(void);
static void motor_outputs_off(void);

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


  g_enc_ok = encoder_init();

  g_drv_ok = drv8301_init();
  if(g_drv_ok)
  {
    g_adc_ok = adc_start();
    pwm_sampling_start();
    g_cal_ok = current_offset_calibrate();
  }

  motor_outputs_off();
  g_motor_on = false;
  g_align_ok = encoder_align();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
    g_vbus = read_vbus();
    g_cur = read_phase_currents();
    (void)encoder_update();
    g_enc = encoder_get_state();
    g_align = encoder_align_get_state();

    if (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET)
    {
      motor_outputs_off();
      g_test_mode = 0U;
    }

    if (!g_align_ok || (g_test_mode == 0U))
    {
      motor_outputs_off();
      HAL_Delay(10);
    }
    else if (g_test_mode == 1U)
    {
      /* Test 1: Khóa trục d tại g_test_theta -> kiểm tra g_enc.elec_angle có khớp không */
      if (!pwm_outputs_is_enabled())
      {
        pwm_outputs_on();
      }

      dq_frame_t vdq = { g_test_vd, 0.0f };
      limit_voltage(&vdq, g_vbus);
      ab_frame_t vab = inverse_park(vdq, sinf(g_test_theta), cosf(g_test_theta));
      pwm_duty_t d = svpwm(vab, g_vbus);
      g_duty = d;
      pwm_write(d.a, d.b, d.c);

      /* Sai số góc điện trong khoảng [-pi, +pi] */
      float err = g_enc.elec_angle - g_test_theta;
      while (err > 3.14159265f)  { err -= ENCODER_TWO_PI; }
      while (err < -3.14159265f) { err += ENCODER_TWO_PI; }
      g_test_angle_err = err;

      HAL_Delay(5);
    }
    else if (g_test_mode == 2U)
    {
      /* Test 2: Chạy Vq theo góc điện từ encoder -> kiểm tra quay mượt cả 2 chiều */
      if (!pwm_outputs_is_enabled())
      {
        pwm_outputs_on();
      }

      float theta_e = get_electrical_angle();
      dq_frame_t vdq = { 0.0f, g_test_vq };
      limit_voltage(&vdq, g_vbus);
      ab_frame_t vab = inverse_park(vdq, sinf(theta_e), cosf(theta_e));
      pwm_duty_t d = svpwm(vab, g_vbus);
      g_duty = d;
      pwm_write(d.a, d.b, d.c);

      /* Cần chu kỳ nhanh (~1 kHz) để không bị trễ pha khi motor quay */
      HAL_Delay(1);
    }
    else
    {
      motor_outputs_off();
      g_test_mode = 0U;
      HAL_Delay(10);
    }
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
  (void)current_sense_on_adc_irq(hadc);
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
