#ifndef __PWM_H
#define __PWM_H

#include "stm32f10x.h"

void PWM_Left_Init(void);
void PWM_Right_Init(void);

//Rate为百分比，范围为-100.0 ~ +100.0，支持一位小数
void Motor_Right_PowerRate_Set(float Rate);
void Motor_Left_PowerRate_Set(float Rate);

#endif
