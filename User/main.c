#include "stm32f10x.h"// Device header
#include <stdio.h>
#include "Delay.h"
#include "OLED.h"//PB8->SCL PB9->SDA
//以上为系统自带或移植的头文件

//以下为自己编写的头文件
//更多.h文件在以下文件内部被包含，这里只列出本文件直接用到的
#include "TIM6.h"
#include "PWM.h"
#include "Encoder.h"
#include "Usart.h"
#include "JY61P.h"
#include "PID_Proc.h"

//main.c文件中定义的函数声明
void TIM6_IRQHandler(void);

int main(void)
{	
	OLED_Init();
	PWM_Left_Init();
	PWM_Right_Init();
	Motor_Left_PowerRate_Set(0);
	Motor_Right_PowerRate_Set(0);
	Encoder_Left_Init();
	Encoder_Right_Init();
	Usart_To_JY61P_Init();
	Usart_To_PC_Init();
	PID_Init_All();
	TIM6_Init();

	while(1)
	{
		JY61P_Data_Proc();//每5ms更新++一次JY61P数据
		PID_Proc_All();//执行所有PID处理程序
	}
}

//定时中断服务函数，每1ms进一次中断
void TIM6_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
		
		TimeCount_Omega++;
		TimeCount_Balance++;
		TimeCount_Speed++;
	}
}
