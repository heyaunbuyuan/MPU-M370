#include "Trans_MPU6050.h"

float roll,yaw;
volatile float pitch = 0.0f;
volatile float yaw_actual = 0.0f;

void GET_MPU6050(void *argument)
{
  /* USER CODE BEGIN GET_MPU6050 */
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(100);
  mpudata MPU_Data = {0};
  /* Infinite loop */
  for(;;)
  {
		    // yaw������״̬��������̬�ֲ����������������ڼ䱣�֣�
    static uint8_t yaw_inited = 0;
    static float yaw_last = 0.0f;
    static float yaw_cont = 0.0f;
    // ��ȡMPU6050��̬�ǣ���ǰд��δ�жϷ���ֵ��
    MPU6050_DMP_Get_Date(&pitch, &roll, &yaw);

    // yaw�������[-180,180]�ؾ���ת����������
    if (!yaw_inited)
    {
        // �״ν���ʱ��ʼ��
        yaw_last = yaw;
        yaw_cont = yaw;
        yaw_inited = 1;
    }
    else
    {
        // ��������yaw��ֵ
        float dyaw = yaw - yaw_last;

        // ������Խ��180�߽絼�µ�����
        if (dyaw > 180.0f)  dyaw -= 360.0f;
        if (dyaw < -180.0f) dyaw += 360.0f;

        // �������ۼ�
        yaw_cont += dyaw;

        // ������һ֡yaw
        yaw_last = yaw;
    }
		
        MPU_Data.pitch = pitch;
        MPU_Data.yaw = yaw_cont;
				yaw_actual = yaw_cont;
        // osMessageQueuePut(MPU_DataHandle, &MPU_Data, 0, 0);
    
    vTaskDelayUntil(&last, period);
  }
  /* USER CODE END GET_MPU6050 */
}