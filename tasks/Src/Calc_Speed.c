#include "Calc_Speed.h"

extern encoder motor1,motor2;

float cal_speed(encoder *motor)
{
  // 根据传入电机对象选择对应编码器计数器
  if(motor == &motor1)
  {
    motor->current_count = __HAL_TIM_GET_COUNTER(&htim1);
  }
  else if(motor == &motor2)
  {
    motor->current_count = __HAL_TIM_GET_COUNTER(&htim2);
  }

  // 总计数 = 溢出累计值 + 当前计数器值
  int32_t count_total = motor->total_count + motor->current_count;

  // 本次采样增量计数
  int32_t count_diff = count_total - motor->last_total_count;

  // 保存本次总计数用于下次差分
  motor->last_total_count = count_total;

  // 速度换算（当前常数对应你的采样周期与减速比/编码器线数配置）
  motor->speed = (float)count_diff * 6000.0f / 1768.0f; // 0.01s 时间间隔

  // 角度累计（连续角，可超过360）
  motor->angle += (float)count_diff * 360.0f / 1768.0f;

  // 显示角限制在 [0, 360)
  motor->angle_display = motor->angle;
  while(motor->angle_display > 360.0f)
  {
    motor->angle_display -= 360.0f;
  }
  while(motor->angle_display < 0)
  {
    motor->angle_display += 360.0f;
  }

  return motor->speed;
}

void calc_speed(void *argument)
{
  /* USER CODE BEGIN calc_speed */
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10);
//	PIDData data = {0};
  /* Infinite loop */
  for(;;)
  {
    cal_speed(&motor1);
    cal_speed(&motor2);
//		data.motor1_angle = motor1.angle;
//		data.motor1_speed = motor1.speed;
//		data.motor2_angle = motor2.angle;
//		data.motor2_speed = motor2.speed;
//		osMessageQueuePut(PID_DataHandle,&data,0,2);
    vTaskDelayUntil(&last, period);
  }
  /* USER CODE END calc_speed */
}