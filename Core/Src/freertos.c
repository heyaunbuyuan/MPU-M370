/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Trans_MPU6050 */
osThreadId_t Trans_MPU6050Handle;
const osThreadAttr_t Trans_MPU6050_attributes = {
  .name = "Trans_MPU6050",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Calc_Speed */
osThreadId_t Calc_SpeedHandle;
const osThreadAttr_t Calc_Speed_attributes = {
  .name = "Calc_Speed",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Contorl_Motor */
osThreadId_t Contorl_MotorHandle;
const osThreadAttr_t Contorl_Motor_attributes = {
  .name = "Contorl_Motor",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for MPU_Data */
osMessageQueueId_t MPU_DataHandle;
const osMessageQueueAttr_t MPU_Data_attributes = {
  .name = "MPU_Data"
};
/* Definitions for PID_Data */
osMessageQueueId_t PID_DataHandle;
const osMessageQueueAttr_t PID_Data_attributes = {
  .name = "PID_Data"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void GET_MPU6050(void *argument);
void calc_speed(void *argument);
void contorl_motor(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of MPU_Data */
  MPU_DataHandle = osMessageQueueNew (2, sizeof(mpudata), &MPU_Data_attributes);

  /* creation of PID_Data */
  PID_DataHandle = osMessageQueueNew (2, sizeof(PIDData), &PID_Data_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Trans_MPU6050 */
  Trans_MPU6050Handle = osThreadNew(GET_MPU6050, NULL, &Trans_MPU6050_attributes);

  /* creation of Calc_Speed */
  Calc_SpeedHandle = osThreadNew(calc_speed, NULL, &Calc_Speed_attributes);

  /* creation of Contorl_Motor */
  Contorl_MotorHandle = osThreadNew(contorl_motor, NULL, &Contorl_Motor_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_GET_MPU6050 */
/**
  * @brief  Function implementing the MPU6050 thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_GET_MPU6050 */
__weak void GET_MPU6050(void *argument)
{
  /* USER CODE BEGIN GET_MPU6050 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END GET_MPU6050 */
}

/* USER CODE BEGIN Header_calc_speed */
/**
* @brief Function implementing the Calc_Speed thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_calc_speed */
__weak void calc_speed(void *argument)
{
  /* USER CODE BEGIN calc_speed */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END calc_speed */
}

/* USER CODE BEGIN Header_contorl_motor */
/**
* @brief Function implementing the Contorl_Motor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_contorl_motor */
__weak void contorl_motor(void *argument)
{
  /* USER CODE BEGIN contorl_motor */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END contorl_motor */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

