/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "MPU6050.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "pid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct{
	uint16_t last_count;
	uint16_t current_count;
	volatile int32_t total_count;
  int32_t last_total_count;
  float speed;
  float angle;
	float angle_display;
}encoder;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
float pitch,roll,yaw;
encoder motor1,motor2;
float kp1_s,ki1_s,kd1_s,kp2_s,ki2_s,kd2_s;
float kp1_p,ki1_p,kd1_p,kp2_p,ki2_p,kd2_p;
pid_type_def P_motor1_s,P_motor2_s,P_motor1_p,P_motor2_p;
float set_speed_1,set_angle_1,set_speed_2,set_angle_2;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

float cal_speed(encoder *motor)
{
  if(motor == &motor1)
  {
    motor->current_count = __HAL_TIM_GET_COUNTER(&htim1);
  }
  else if(motor == &motor2)
  {
    motor->current_count = __HAL_TIM_GET_COUNTER(&htim2);
  }
  int32_t count_total = motor->total_count + motor->current_count; 
  int32_t count_diff = count_total - motor->last_total_count;
  motor->last_total_count = count_total;
  motor->speed = (float)count_diff * 6000.0f/1768.0f; // 0.01s的时间间隔
  motor->angle += (float)count_diff * 360.0f/1768.0f;
	motor->angle_display = motor->angle;
  while(motor->angle_display> 360.0f)
  {
    motor->angle_display -= 360.0f;
  }
	while(motor->angle_display<0)
	{
		motor->angle_display += 360.0f;
	}
  return motor->speed;
}


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  MPU6050_DMP_init();
	HAL_TIM_Base_Start_IT(&htim3);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  float PID1_s[3] = {kp1_s = 5.0f,ki1_s = 0.001f,kd1_s};
  float PID2_s[3] = {kp2_s = 5.0f,ki2_s = 0.001f,kd2_s};
  float PID1_p[3] = {kp1_p = 1.0f,ki1_p = 0.0001f,kd1_p};
  float PID2_p[3] = {kp2_p = 1.0f,ki2_p = 0.0001f,kd2_p};
  PID_init(&P_motor1_s,PID_POSITION,PID1_s,999,800);
  PID_init(&P_motor2_s,PID_POSITION,PID2_s,999,800);
  PID_init(&P_motor1_p,PID_POSITION,PID1_p,300,200);
  PID_init(&P_motor2_p,PID_POSITION,PID2_p,300,200);
	
  int pwm1 = 0,pwm2 = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
		__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,0);

  while (1)
  {
    static uint8_t yaw_inited = 0;
    static float yaw_last = 0.0f;
    static float yaw_cont = 0.0f;

    MPU6050_DMP_Get_Date(&pitch, &roll, &yaw);

    // yaw解包: [-180,180] -> 连续角度
    if (!yaw_inited)
    {
        yaw_last = yaw;
        yaw_cont = yaw;
        yaw_inited = 1;
    }
    else
    {
        float dyaw = yaw - yaw_last;
        if (dyaw > 180.0f)  dyaw -= 360.0f;
        if (dyaw < -180.0f) dyaw += 360.0f;
        yaw_cont += dyaw;
        yaw_last = yaw;
    }

    set_angle_1 = pitch;
    set_angle_2 = yaw_cont;

    PID_calc(&P_motor1_p, motor1.angle, set_angle_1);
    PID_calc(&P_motor2_p, motor2.angle, set_angle_2);
    set_speed_1 = P_motor1_p.out;
    set_speed_2 = P_motor2_p.out;

    if (fabsf(set_angle_1 - motor1.angle) < 2.0f)
    {
        set_speed_1 = 0.0f;
    }
    if (fabsf(set_angle_2 - motor2.angle) < 3.0f)
    {
        set_speed_2 = 0.0f;
    }

    PID_calc(&P_motor1_s, motor1.speed, set_speed_1);
    PID_calc(&P_motor2_s, motor2.speed, set_speed_2);

    pwm1 = (int)P_motor1_s.out;
    pwm2 = (int)P_motor2_s.out;

    if (pwm1 > 0)
    {
        HAL_GPIO_WritePin(GPIOA, Motor1_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, Motor1_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm1);
    }
    else if (pwm1 < 0)
    {
        HAL_GPIO_WritePin(GPIOA, Motor1_IN2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, Motor1_IN1_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, -pwm1);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    }

    if (pwm2 > 0)
    {
        HAL_GPIO_WritePin(GPIOA, Motor2_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, Motor2_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm2);
    }
    else if (pwm2 < 0)
    {
        HAL_GPIO_WritePin(GPIOA, Motor2_IN2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, Motor2_IN1_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, -pwm2);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    }
  }
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  if(htim == &htim1)
  {
		motor1.current_count = __HAL_TIM_GET_COUNTER(&htim1);
		uint8_t is_down = __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim1);
		if(is_down&&motor1.current_count>motor1.last_count)
		{
			motor1.total_count -= 65536;
		}
		if(!is_down&&motor1.current_count<motor1.last_count)
		{
			motor1.total_count += 65536;
		}
		motor1.last_count = motor1.current_count;
  }
  // 定时器2溢出
  else if(htim == &htim2)
  {
		motor2.current_count = __HAL_TIM_GET_COUNTER(&htim2);
		uint8_t is_down = __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim2);
		if(is_down&&motor2.current_count>motor2.last_count)
		{
			motor2.total_count -= 65536;
		}
		if(!is_down&&motor2.current_count<motor2.last_count)
		{
			motor2.total_count += 65536;
		}
		motor2.last_count = motor2.current_count;
  }
	if(htim == &htim3)
	{
			cal_speed(&motor1);
      cal_speed(&motor2);

	}
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
