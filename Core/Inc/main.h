/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "cmsis_os.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef struct{
	uint16_t last_count;
	uint16_t current_count;
	volatile int32_t total_count;
  int32_t last_total_count;
  float speed;
  float angle;
	float angle_display;
}encoder;
typedef struct{
	float pitch;
	float roll;
	float yaw;
}mpudata;
typedef struct{
	float motor1_speed;
  float motor1_angle;
	float motor2_speed;
	float motor2_angle;
}PIDData;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern osMessageQueueId_t MPU_DataHandle;
extern osMessageQueueId_t PID_DataHandle;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Motor1_IN1_Pin GPIO_PIN_2
#define Motor1_IN1_GPIO_Port GPIOA
#define Motor1_IN2_Pin GPIO_PIN_3
#define Motor1_IN2_GPIO_Port GPIOA
#define Motor2_IN1_Pin GPIO_PIN_4
#define Motor2_IN1_GPIO_Port GPIOA
#define Motor2_IN2_Pin GPIO_PIN_5
#define Motor2_IN2_GPIO_Port GPIOA
#define PWM1_Pin GPIO_PIN_6
#define PWM1_GPIO_Port GPIOA
#define PWM2_Pin GPIO_PIN_7
#define PWM2_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
