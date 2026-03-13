#include "Control_Motor.h"
#include "Calc_Speed.h"

extern encoder motor1,motor2;
extern float kp1_s,ki1_s,kd1_s,kp2_s,ki2_s,kd2_s;
extern float kp1_p,ki1_p,kd1_p,kp2_p,ki2_p,kd2_p;
extern pid_type_def P_motor1_s,P_motor2_s,P_motor1_p,P_motor2_p;
extern float pitch,yaw_actual;

void contorl_motor(void *argument)
{
  /* USER CODE BEGIN contorl_motor */
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10);
  /* Infinite loop */
  float set_angle_1 = 0.0f,set_angle_2 = 0.0f,set_speed_1 = 0.0f,set_speed_2 = 0.0f;
  for(;;)
  {
//		mpudata MPU_Data = {0};
//		PIDData PID_Data = {0};
  
//    osMessageQueueGet(MPU_DataHandle,&MPU_Data,0,2);
    taskENTER_CRITICAL();
    float pitch_local = pitch; 
    float yaw_local = yaw_actual;
    float motor1_angle_local = motor1.angle;
    float motor1_speed_local = motor1.speed;
    float motor2_angle_local = motor2.angle;
    float motor2_speed_local = motor2.speed;
    taskEXIT_CRITICAL();
    set_angle_1 = pitch_local;
    set_angle_2 = yaw_local;
    
//		osMessageQueueGet(MPU_DataHandle,&PID_Data,0,2);
//		
//		float motor1_angle = PID_Data.motor1_angle;
//		float motor1_speed = PID_Data.motor1_speed;
//		float motor2_angle = PID_Data.motor2_angle;
//		float motor2_speed = PID_Data.motor2_speed;
       // 外环（位置环）输出速度目标
   PID_calc(&P_motor1_p, motor1_angle_local, set_angle_1);
   PID_calc(&P_motor2_p, motor2_angle_local, set_angle_2);
   set_speed_1 = P_motor1_p.out;
   set_speed_2 = P_motor2_p.out;

   // 位置误差死区：误差很小时将速度目标置零，抑制抖动
   if (fabsf(set_angle_1 - motor1_angle_local) < 1.0f)
   {
       set_speed_1 = 0.0f;
   }
   if (fabsf(set_angle_2 - motor2_angle_local) < 3.0f)
   {
       set_speed_2 = 0.0f;
   }

    // 内环（速度环）输出PWM控制量
    PID_calc(&P_motor1_s, motor1_speed_local, set_speed_1);
    PID_calc(&P_motor2_s, motor2_speed_local, set_speed_2);

    // 将PID输出转为PWM占空比
    int pwm1 = (int)P_motor1_s.out;
    int pwm2 = (int)P_motor2_s.out;
    /* 最小驱动补偿参数 */
    const int PWM_MAX   = 999;
    const int PWM_MIN_1 = 30;   // 电机1最小可动PWM，后续实测微调
    const int PWM_MIN_2 = 0;   // 电机2最小可动PWM
    const float ERR_HOLD_1 = 0.8f;
    const float ERR_HOLD_2 = 0.8f;

    /* 当前角度误差 */
    float e1 = set_angle_1 - motor1_angle_local;
    float e2 = set_angle_2 - motor2_angle_local;

    /* 小误差区停转 + 清积分，抑制低速抖动与积分堆积 */
    if (fabsf(e1) < ERR_HOLD_1) {
        pwm1 = 0;
        P_motor1_s.Iout = 0.0f;
    }
    if (fabsf(e2) < ERR_HOLD_2) {
        pwm2 = 0;
        P_motor2_s.Iout = 0.0f;
    }

    /* 非零但不足以克服静摩擦时，抬到最小驱动 */
    if (pwm1 > 0 && pwm1 < PWM_MIN_1)  pwm1 = PWM_MIN_1;
    if (pwm1 < 0 && -pwm1 < PWM_MIN_1) pwm1 = -PWM_MIN_1;
    if (pwm2 > 0 && pwm2 < PWM_MIN_2)  pwm2 = PWM_MIN_2;
    if (pwm2 < 0 && -pwm2 < PWM_MIN_2) pwm2 = -PWM_MIN_2;

    /* 最大限幅保护 */
    if (pwm1 >  PWM_MAX) pwm1 =  PWM_MAX;
    if (pwm1 < -PWM_MAX) pwm1 = -PWM_MAX;
    if (pwm2 >  PWM_MAX) pwm2 =  PWM_MAX;
    if (pwm2 < -PWM_MAX) pwm2 = -PWM_MAX;
    // 电机1方向与PWM输出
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

    // 电机2方向与PWM输出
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
    


    vTaskDelayUntil(&last, period);
  }
  /* USER CODE END contorl_motor */
}