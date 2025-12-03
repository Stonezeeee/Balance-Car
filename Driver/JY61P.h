#ifndef __JY61P_H
#define __JY61P_H

#include "stm32f10x.h"

//    加速度       角速度     翻滚角 俯仰角 偏航角
extern float Ax, Ay, Az, Wx, Wy, Wz, Roll, Pitch, Yaw;
extern const float g;

void Usart_To_JY61P_Init(void);
void JY61P_Data_Proc(void);

#endif
