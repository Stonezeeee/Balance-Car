/*
11.23模仿铁头山羊写的多环直立环，系统反应缓慢

    //中间环直立环PID初始化，中间环又分两个串级内环，分别初始化
    PID_Init(&PID_Theta, 0, 0, 0, 5);//4, 0, 0
    PID_Limit_Init(&PID_Theta, 12.57, -12.57);
    PID_Init(&PID_Theta_dot, 10, 0, 0, 5);//10, 10, 0
    PID_Limit_Init(&PID_Theta_dot, 125.7, -125.7);
//中间环直立环PID相关变量
float SetPoint_Balance = 0;//直立环的总设定值
PID_TypeDef PID_Theta;
float SetPoint_Theta = 0;
PID_TypeDef PID_Theta_dot;
float SetPoint_Theta_dot = 0;
//中间环直立环PID处理程序，每5ms执行一次
void PID_Balance_Proc(float SetPoint)
{
    if(TimeCount_Balance < 5) return;
    TimeCount_Balance = 0;

    //直立第一环处理
    float Theta = Roll * 0.01745329;//将度转为弧度
    SetPoint_Theta = SetPoint;
    PID_Chanege_SetPoint(&PID_Theta, SetPoint_Theta);
    float CO_Theta = PID_Proc(&PID_Theta, Theta);

    //直立第二环处理
    float Theta_dot = Wx * 0.01745329;//将度/s转为rad/s
    SetPoint_Theta_dot = CO_Theta;
    PID_Chanege_SetPoint(&PID_Theta_dot, SetPoint_Theta_dot);
    float CO_Theta_dot = PID_Proc(&PID_Theta_dot, Theta_dot);

    //数据转换赋给Omega环的SetPoint
    float Temp1 = (g * q_sin(Roll) - CO_Theta_dot * Lp) / q_cos(Roll);//这里用度单位的变量计算快速三角函数
    float Temp2 = 1.0/Rw*Temp1*5*1e-3;
    SetPoint_Omega_Left += Temp2;
    SetPoint_Omega_Right += Temp2;
    if(SetPoint_Omega_Left > 30) SetPoint_Omega_Left = 30;
    if(SetPoint_Omega_Right > 30) SetPoint_Omega_Right = 30;
    if(SetPoint_Omega_Left < -30) SetPoint_Omega_Left = -30;
    if(SetPoint_Omega_Right < -30) SetPoint_Omega_Right = -30;//内环设定值是积分得来，需要进行限幅
}
*/

/*
	//中间环小车直立环PID初始化
	//-1.25, -2.0, -0.0105
	//-0.91, -0.5, -0.0085
	PID_Init(&PID_Balance, -0.91, -0.5, -0.0085, 5);
	PID_Limit_Init(&PID_Balance, 30, -30);
*/

/*
void PID_Balance_Proc(float SetPoint);
//中间环小车直立环PID处理程序，每5ms执行一次
void PID_Balance_Proc(float SetPoint)
{
	if(TimeCount_Balance < 5) return;
	TimeCount_Balance = 0;

	PID_Chanege_SetPoint(&PID_Balance, SetPoint_Balance);
	float CO = PID_Proc(&PID_Balance, Roll);

	SetPoint_Omega_Left = SetPoint_Omega_Right = CO;//输出车轮角速度传递给内环
}
*/

/*
JY60模块代码
volatile uint8_t JY60_Data[40];//0-10为加速度 11-21为角速度 22-32为角度，多设置防止数组越界
volatile uint16_t P_JY60_Data = 0;//JY60_Data数组当前指针位置
volatile uint8_t JY60_RxFlag = 0;

void USART2_IRQHandler(void);
void USART2_IRQHandler(void)
{
	if(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == SET)
	{
		USART_ClearITPendingBit(USART2, USART_IT_RXNE);

		JY60_Data[P_JY60_Data++] = USART_ReceiveData(USART2);
		if(P_JY60_Data >= 33)
		{
			JY60_RxFlag = 1;
			P_JY60_Data = 0;
		}
	}
}

void Usart_To_JY60_Init(void);
//PA2->Tx  PA3->Rx
void Usart_To_JY60_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_Parity = USART_Parity_No;//无需奇偶校验
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART2, &USART_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);//使用串口中断

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}
*/

/*采用T法双通道双边沿检测测速的Encoder.c代码，输入捕获中断过度消耗CPU资源
#include "stm32f10x.h"
#include "Delay.h"
#include <stdio.h>

void Encoder_Left_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72-1;
    TIM_TimeBaseInitStructure.TIM_Period = 65536-1;//1us计数器+1
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1 | TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;//初始上升沿
    TIM_ICInitStructure.TIM_ICFilter = 0x0f;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    //TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12, TIM_ICPolarity_Falling, TIM_ICPolarity_Falling);不使用编码器模式，从而默认使用内部时钟

    TIM_ITConfig(TIM4, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_Update, ENABLE);
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
    
    TIM_Cmd(TIM4, ENABLE);
}

void Encoder_Right_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72-1;
    TIM_TimeBaseInitStructure.TIM_Period = 65536-1;
    TIM_TimeBaseInit(TIM5, &TIM_TimeBaseInitStructure);

    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1 | TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICFilter = 0x0f;
    TIM_ICInit(TIM5, &TIM_ICInitStructure);

    //TIM_EncoderInterfaceConfig(TIM5, TIM_EncoderMode_TI12, TIM_ICPolarity_Falling, TIM_ICPolarity_Rising);

    TIM_ITConfig(TIM5, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_Update, ENABLE);
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
    
    TIM_Cmd(TIM5, ENABLE);
}

volatile int32_t Encoder_Left[2] = {0, 0};
volatile uint16_t CH1_TIM4_Capture = 0, CH2_TIM4_Capture = 0, CH1_TIM4_Capture_Last = 0, CH2_TIM4_Capture_Last = 0;
volatile int8_t Direction_Left = 0;
volatile uint8_t Flag_TIM4_CH1_Edge = 1, Flag_TIM4_CH2_Edge = 1;//1为上升沿 0为下降沿
volatile uint16_t Cnt_TIM4_Update = 0;
volatile float Speed_Left[2] = {0, 0};
void TIM4_IRQHandler(void)
{
    int64_t Time_Diff_Left;

    if(TIM_GetITStatus(TIM4, TIM_IT_CC1) == SET)
    {
        CH1_TIM4_Capture = TIM_GetCapture1(TIM4);

        //计算时间差
        Time_Diff_Left = (uint32_t)CH1_TIM4_Capture + (uint32_t)Cnt_TIM4_Update*65536 - CH1_TIM4_Capture_Last;

        //判断方向
        if(Flag_TIM4_CH1_Edge == 1)
        {
            Direction_Left = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7) == 1) ? -1 : 1;
        }
        else
        {
            Direction_Left = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7) == 1) ? 1 : -1;
        }

        //数据更新
        if(Time_Diff_Left > 0)
        {
            Encoder_Left[0] = Encoder_Left[1];
            Encoder_Left[1] += Direction_Left;
            Speed_Left[0] = Speed_Left[1];
            Speed_Left[1] = 7104.7502 / Time_Diff_Left * Direction_Left;
            if((Speed_Left[1]-Speed_Left[0] > 2) || (Speed_Left[1]-Speed_Left[0] < -2)) Speed_Left[1] = Speed_Left[0];//消除突变毛刺
        }

        //切换捕获边沿
        if(Flag_TIM4_CH1_Edge == 1)
        {
            TIM_OC1PolarityConfig(TIM4, TIM_OCPolarity_Low);
            Flag_TIM4_CH1_Edge = 0;
        }
        else
        {
            TIM_OC1PolarityConfig(TIM4, TIM_OCPolarity_High);
            Flag_TIM4_CH1_Edge = 1;
        }
        
        //更新变量
        CH1_TIM4_Capture_Last = CH1_TIM4_Capture;
        Cnt_TIM4_Update = 0;

        TIM_ClearITPendingBit(TIM4, TIM_IT_CC1);
    }

    if(TIM_GetITStatus(TIM4, TIM_IT_CC2) == SET)
    {
        CH2_TIM4_Capture = TIM_GetCapture2(TIM4);

        //计算时间差
        Time_Diff_Left = (uint32_t)CH2_TIM4_Capture + (uint32_t)Cnt_TIM4_Update*65536 - CH2_TIM4_Capture_Last;

        //判断方向
        if(Flag_TIM4_CH2_Edge == 1)
        {
            Direction_Left = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_6) == 0) ? -1 : 1;
        }
        else
        {
            Direction_Left = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_6) == 0) ? 1 : -1;
        }

        //数据更新
        if(Time_Diff_Left > 0)
        {
            Encoder_Left[0] = Encoder_Left[1];
            Encoder_Left[1] += Direction_Left;
            Speed_Left[0] = Speed_Left[1];
            Speed_Left[1] = 7104.7502 / Time_Diff_Left * Direction_Left;
            if((Speed_Left[1]-Speed_Left[0] > 2) || (Speed_Left[1]-Speed_Left[0] < -2)) Speed_Left[1] = Speed_Left[0];//消除突变毛刺
        }

        //切换捕获边沿
        if(Flag_TIM4_CH2_Edge == 1)
        {
            TIM_OC2PolarityConfig(TIM4, TIM_OCPolarity_Low);
            Flag_TIM4_CH2_Edge = 0;
        }
        else
        {
            TIM_OC2PolarityConfig(TIM4, TIM_OCPolarity_High);
            Flag_TIM4_CH2_Edge = 1;
        }
        
        //更新变量
        CH2_TIM4_Capture_Last = CH2_TIM4_Capture;
        Cnt_TIM4_Update = 0;

        TIM_ClearITPendingBit(TIM4, TIM_IT_CC2);
    }

    if(TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

        Cnt_TIM4_Update++;
    }
}

volatile int32_t Encoder_Right[2] = {0, 0};
volatile uint16_t CH1_TIM5_Capture = 0, CH2_TIM5_Capture = 0, CH1_TIM5_Capture_Last = 0, CH2_TIM5_Capture_Last = 0;
volatile int8_t Direction_Right = 0;
volatile uint8_t Flag_TIM5_CH1_Edge = 1, Flag_TIM5_CH2_Edge = 1;//1为上升沿 0为下降沿
volatile uint16_t Cnt_TIM5_Update = 0;
volatile float Speed_Right[2] = {0, 0};
void TIM5_IRQHandler(void)
{
    int64_t Time_Diff_Right;

    if(TIM_GetITStatus(TIM5, TIM_IT_CC1) == SET)
    {
        CH1_TIM5_Capture = TIM_GetCapture1(TIM5);

        //计算时间差
        Time_Diff_Right = (uint32_t)CH1_TIM5_Capture + (uint32_t)Cnt_TIM5_Update*65536 - CH1_TIM5_Capture_Last;

        //判断方向
        if(Flag_TIM5_CH1_Edge == 1)
        {
            Direction_Right = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0) ? -1 : 1;
        }
        else
        {
            Direction_Right = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0) ? 1 : -1;
        }

        //数据更新
        if(Time_Diff_Right > 0)
        {
            Encoder_Right[0] = Encoder_Right[1];
            Encoder_Right[1] += Direction_Right;
            Speed_Right[0] = Speed_Right[1];
            Speed_Right[1] = 7104.7502 / Time_Diff_Right * Direction_Right;
            if((Speed_Right[1]-Speed_Right[0] > 2) || (Speed_Right[1]-Speed_Right[0] < -2)) Speed_Right[1] = Speed_Right[0];//消除突变毛刺
        }

        //切换捕获边沿
        if(Flag_TIM5_CH1_Edge == 1)
        {
            TIM_OC1PolarityConfig(TIM5, TIM_OCPolarity_Low);
            Flag_TIM5_CH1_Edge = 0;
        }
        else
        {
            TIM_OC1PolarityConfig(TIM5, TIM_OCPolarity_High);
            Flag_TIM5_CH1_Edge = 1;
        }
        
        //更新变量
        CH1_TIM5_Capture_Last = CH1_TIM5_Capture;
        Cnt_TIM5_Update = 0;

        TIM_ClearITPendingBit(TIM5, TIM_IT_CC1);
    }

    if(TIM_GetITStatus(TIM5, TIM_IT_CC2) == SET)
    {
        CH2_TIM5_Capture = TIM_GetCapture2(TIM5);

        //计算时间差
        Time_Diff_Right = (uint32_t)CH2_TIM5_Capture + (uint32_t)Cnt_TIM5_Update*65536 - CH2_TIM5_Capture_Last;

        //判断方向
        if(Flag_TIM5_CH2_Edge == 1)
        {
            Direction_Right = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 1) ? -1 : 1;
        }
        else
        {
            Direction_Right = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 1) ? 1 : -1;
        }

        //数据更新
        if(Time_Diff_Right > 0)
        {
            Encoder_Right[0] = Encoder_Right[1];
            Encoder_Right[1] += Direction_Right;
            Speed_Right[0] = Speed_Right[1];
            Speed_Right[1] = 7104.7502 / Time_Diff_Right * Direction_Right;
            if((Speed_Right[1]-Speed_Right[0] > 2) || (Speed_Right[1]-Speed_Right[0] < -2)) Speed_Right[1] = Speed_Right[0];//消除突变毛刺
        }

        //切换捕获边沿
        if(Flag_TIM5_CH2_Edge == 1)
        {
            TIM_OC2PolarityConfig(TIM5, TIM_OCPolarity_Low);
            Flag_TIM5_CH2_Edge = 0;
        }
        else
        {
            TIM_OC2PolarityConfig(TIM5, TIM_OCPolarity_High);
            Flag_TIM5_CH2_Edge = 1;
        }
        
        //更新变量
        CH2_TIM5_Capture_Last = CH2_TIM5_Capture;
        Cnt_TIM5_Update = 0;

        TIM_ClearITPendingBit(TIM5, TIM_IT_CC2);
    }

    if(TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM5, TIM_IT_Update);

        Cnt_TIM5_Update++;
    }
}

float Angle_Get_Left(void)
{
    return (Encoder_Left[0]+Encoder_Left[1])/2 * 7104.7502 * 1e-6;
}

float Omega_Get_Left(void)
{
    return (Speed_Left[0] + Speed_Left[1])/2;
}

float Angle_Get_Right(void)
{
    return (Encoder_Right[0]+Encoder_Right[1])/2 * 7104.7502 * 1e-6;
}

float Omega_Get_Right(void)
{
    return (Speed_Right[0] + Speed_Right[1])/2;
}
*/

/*
	//float Kp = 1.765, Ki = 0.02, Kd = 0.23;第一次自己尝试的pid参数，保存备用
	//float Kp = 2.35*0.6, Ki = 0, Kd = 1.05*0.6;第二次跟b站教学的pid参数，未考虑电机死区
	//float Stand_Kp = 1.805*0.75, Stand_Ki = 0, Stand_Kd = 0*0.75;第三次加上电机死区处理，未加速度环

	const float g = 9.8;
	//    加速度       角速度     翻滚角 俯仰角 偏航角
	float Ax, Ay, Az, Wx, Wy, Wz, Roll, Pitch, Yaw;

	float Stand_Target = -0.3, Stand_Actual, Stand_Out_Now, Stand_Error_Now, Stand_Error_Last, Stand_Error_Sum;
	float Stand_Kp = 0.6, Stand_Ki = 0, Stand_Kd = 0;

	float Speed_Target, Speed_Actual, Speed_Out_Now, Speed_Error_Now, Speed_Error_Last, Speed_Error_Sum;
	float Speed_Kp = 0.75, Speed_Ki = 0.18, Speed_Kd = 0;

	//电机有3%的死区
	// if(Stand_Out_Now > 0)
	// {
	// 	Motor_Left_PowerRate_Set(Stand_Out_Now+3);
	// 	Motor_Right_PowerRate_Set(Stand_Out_Now+3);
	// }
	// else
	// {
	// 	Motor_Left_PowerRate_Set(Stand_Out_Now-3);
	// 	Motor_Right_PowerRate_Set(Stand_Out_Now-3);
	// }

	void Speed_PID_Proc(void);
	void Speed_PID_Proc(void)//内环电机速度环
	{
		if(TimeCount_PID_Speed < 10) return;
		TimeCount_PID_Speed = 0;

		//Speed_Actual = (Encoder_Left_Get() + Encoder_Right_Get())/2.0 - 32768;
		Speed_Error_Last = Speed_Error_Now;
		Speed_Error_Now = Speed_Target - Speed_Actual;
		Speed_Error_Sum += Speed_Error_Now;

		Speed_Out_Now = Speed_Kp*Speed_Error_Now + Speed_Ki*Speed_Error_Sum + Speed_Kd*(Speed_Error_Now - Speed_Error_Last);

		Motor_Left_PowerRate_Set(Speed_Out_Now);
		Motor_Right_PowerRate_Set(Speed_Out_Now);

		if(Speed_Actual>=0)
			OLED_ShowNum(1, 1, Speed_Actual, 5);
		else
		{
			OLED_ShowChar(1, 1, '-');
			OLED_ShowNum(1, 2, -Speed_Actual, 4);
		}
	}

	void Stand_PID_Proc(void);
	void Stand_PID_Proc(void)//外环姿态直立环
	{
		if(TimeCount_PID_Stand < 50) return;//JY60回传频率为20Hz,每50ms进行一次PID调控
		TimeCount_PID_Stand = 0;

		Stand_Actual = Roll;
		Stand_Error_Last = Stand_Error_Now;
		Stand_Error_Now = Stand_Actual - Stand_Target;
		Stand_Error_Sum += Stand_Error_Now;
		//积分限幅，防止误差积分无限制加大
		if(Stand_Error_Sum > 100) Stand_Error_Sum = 100;
		if(Stand_Error_Sum < -100) Stand_Error_Sum = -100;

		Stand_Out_Now = Stand_Kp*Stand_Error_Now + Stand_Ki*Stand_Error_Sum + Stand_Kd*(Stand_Error_Now-Stand_Error_Last);
		Speed_Target = Stand_Out_Now;

	}

	void JY60_Data_Proc(void);
	void JY60_Data_Proc(void)
	{
		if(JY60_RxFlag == 0) return;
		JY60_RxFlag = 0;
		
		Ax = (short)( ((short)JY60_Data[3]<<8) | JY60_Data[2] )/32768.0*16*g;
		Ay = (short)( ((short)JY60_Data[5]<<8) | JY60_Data[4] )/32768.0*16*g;
		Az = (short)( ((short)JY60_Data[7]<<8) | JY60_Data[6] )/32768.0*16*g;

		Wx = (short)( ((short)JY60_Data[14]<<8) | JY60_Data[13] )/32768.0*2000;
		Wy = (short)( ((short)JY60_Data[16]<<8) | JY60_Data[15] )/32768.0*2000;
		Wz = (short)( ((short)JY60_Data[18]<<8) | JY60_Data[17] )/32768.0*2000;

		Roll = (short)( ((short)JY60_Data[25]<<8) | JY60_Data[24] )/32768.0*180;
		Pitch = (short)( ((short)JY60_Data[27]<<8) | JY60_Data[26] )/32768.0*180;
		Yaw = (short)( ((short)JY60_Data[29]<<8) | JY60_Data[28] )/32768.0*180;
	}
*/