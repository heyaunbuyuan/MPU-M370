#include "main.h"
#include "cmsis_os.h"
#include "i2c.h"
#include "tim.h"
#include "gpio.h"
#include "MPU6050.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "pid.h"
float cal_speed(encoder *motor);