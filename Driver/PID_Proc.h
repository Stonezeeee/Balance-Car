#ifndef __PID_PROC_H
#define __PID_PROC_H

#include "stm32f10x.h"// Device header

extern const float g;
extern volatile uint32_t TimeCount_Balance, TimeCount_Omega, TimeCount_Speed;

void PID_Init_All(void);
void PID_Proc_All(void);

#endif
