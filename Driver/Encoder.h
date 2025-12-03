#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"
#include "Delay.h"
#include <stdio.h>

void Encoder_Left_Init(void);
void Encoder_Right_Init(void);

float Angle_Get_Left(void);
float Omega_Get_Left(void);

float Angle_Get_Right(void);
float Omega_Get_Right(void);

#endif
