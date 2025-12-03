#include "stm32f10x.h"// Device header
#include "PID_Proc.h"

#include "PID_Core.h"
#include "JY61P.h"
#include "Quick_Angle.h"
#include "Encoder.h"
#include "PWM.h"

volatile uint32_t TimeCount_Balance = 0, TimeCount_Omega = 0, TimeCount_Speed = 0;

//内环车轮角速度控制环PID相关变量
PID_TypeDef PID_Omega_Left, PID_Omega_Right;
float SetPoint_Omega_Left = 0, SetPoint_Omega_Right = 0;

//中间环直立环PID相关变量
PID_TypeDef PID_Balance;
float SetPoint_Balance = 0;

//外环速度环PID相关变量
float SetPoint_Speed = 0;
PID_TypeDef PID_Speed;

const float Lp = 0.035, Rw = 0.0335;

void PID_Init_All(void)
{
    //内环车轮角速度控制环PID初始化
	PID_Init(&PID_Omega_Left, 0.95, 40, 0, 1);
	PID_Init(&PID_Omega_Right, 0.95, 40, 0, 1);
	PID_Limit_Init(&PID_Omega_Left, 12, -12);
	PID_Limit_Init(&PID_Omega_Right, 12, -12);

    //中间环直立环PID初始化
	//-1.25, -2.0, -0.0105
	//-0.91, -0.5, -0.0085
	PID_Init(&PID_Balance, -0.78, 0, -0.01, 5);
	PID_Limit_Init(&PID_Balance, 30, -30);

    //外环速度环PID初始化
    PID_Init(&PID_Speed, 48, 50.0/200, 0, 100);//55, 50.0/200, 0,
    PID_Limit_Init(&PID_Speed, 10, -10);
}

//内环车轮角速度控制环PID处理程序，每1ms执行一次
void PID_Omega_Proc(float SetPoint_Left, float SetPoint_Right)
{
	if(TimeCount_Omega < 1) return;
	TimeCount_Omega = 0;

	float Omega_Left = Omega_Get_Left();
	float Omega_Right = Omega_Get_Right();
	PID_Chanege_SetPoint(&PID_Omega_Left, SetPoint_Left);
	PID_Chanege_SetPoint(&PID_Omega_Right, SetPoint_Right);
	float CO_Left = PID_Proc(&PID_Omega_Left, Omega_Left);
	float CO_Right = PID_Proc(&PID_Omega_Right, Omega_Right);//输出为电压大小

	Motor_Left_PowerRate_Set(CO_Left/0.12);
	Motor_Right_PowerRate_Set(CO_Right/0.12);//输出电压值转成百分比传递给电机
}

//中间环直立环PID处理程序，每5ms执行一次
void PID_Balance_Proc(float SetPoint)
{
	if(TimeCount_Balance < 5) return;
	TimeCount_Balance = 0;

	PID_Chanege_SetPoint(&PID_Balance, SetPoint);
	float CO = PID_Proc(&PID_Balance, Roll);

	SetPoint_Omega_Left = SetPoint_Omega_Right = CO;//输出车轮角速度传递给内环
}

//外环速度环PID处理程序，每100ms执行一次
void PID_Speed_Proc(float SetPoint)
{
    if(TimeCount_Speed < 100) return;
    TimeCount_Speed = 0;

    float Speed = (Omega_Get_Left() + Omega_Get_Right())/2 * Rw;//单位m/s
    PID_Chanege_SetPoint(&PID_Speed, SetPoint);
    float CO = PID_Proc(&PID_Speed, Speed);

    SetPoint_Balance = CO;
}

void PID_Proc_All(void)
{
    PID_Omega_Proc(SetPoint_Omega_Left, SetPoint_Omega_Right);
    PID_Balance_Proc(SetPoint_Balance);
    PID_Speed_Proc(SetPoint_Speed);
}
