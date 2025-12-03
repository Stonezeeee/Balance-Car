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
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICFilter = 0x0f;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    //TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12, TIM_ICPolarity_Falling, TIM_ICPolarity_Falling);不使用编码器模式，从而默认使用内部时钟

    TIM_ITConfig(TIM4, TIM_IT_CC1 | TIM_IT_Update, ENABLE);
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
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICFilter = 0x0f;
    TIM_ICInit(TIM5, &TIM_ICInitStructure);

    //TIM_EncoderInterfaceConfig(TIM5, TIM_EncoderMode_TI12, TIM_ICPolarity_Falling, TIM_ICPolarity_Rising);

    TIM_ITConfig(TIM5, TIM_IT_CC1 | TIM_IT_Update, ENABLE);
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
    
    TIM_Cmd(TIM5, ENABLE);
}

volatile int32_t Encoder_Left = 0;
volatile uint16_t CH1_TIM4_Capture = 0, CH1_TIM4_Capture_Last = 0;
volatile int8_t Direction_Left = 0;
volatile uint16_t Cnt_TIM4_Update = 0;
volatile float Speed_Left = 0;
volatile int64_t Time_Diff_Left;
void TIM4_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM4, TIM_IT_CC1) == SET)
    {
        CH1_TIM4_Capture = TIM_GetCapture1(TIM4);

        //计算时间差
        Time_Diff_Left = (uint32_t)CH1_TIM4_Capture + (uint32_t)Cnt_TIM4_Update*65536 - CH1_TIM4_Capture_Last;

        //判断方向
        int8_t Temp_Direcrion = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7) == 1) ? -1 : 1;
        if(Temp_Direcrion + Direction_Left == 0) Direction_Left = 0;//防止换向波形异常
        else Direction_Left = Temp_Direcrion;

        //数据更新
        Encoder_Left += Direction_Left;
        
        //更新变量
        CH1_TIM4_Capture_Last = CH1_TIM4_Capture;
        Cnt_TIM4_Update = 0;

        TIM_ClearITPendingBit(TIM4, TIM_IT_CC1);
    }

    if(TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

        Cnt_TIM4_Update++;
    }
}

volatile int32_t Encoder_Right = 0;
volatile uint16_t CH1_TIM5_Capture = 0, CH1_TIM5_Capture_Last = 0;
volatile int8_t Direction_Right = 0;
volatile uint16_t Cnt_TIM5_Update = 0;
volatile float Speed_Right = 0;
volatile int64_t Time_Diff_Right;
void TIM5_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM5, TIM_IT_CC1) == SET)
    {
        CH1_TIM5_Capture = TIM_GetCapture1(TIM5);

        //计算时间差
        Time_Diff_Right = (uint32_t)CH1_TIM5_Capture + (uint32_t)Cnt_TIM5_Update*65536 - CH1_TIM5_Capture_Last;

        //判断方向
        int8_t Temp_Direcrion = (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1) == 0) ? -1 : 1;
        if(Temp_Direcrion + Direction_Right == 0) Direction_Right = 0;//防止换向波形异常
        else Direction_Right = Temp_Direcrion;

        //数据更新
        Encoder_Right += Direction_Right;
        
        //更新变量
        CH1_TIM5_Capture_Last = CH1_TIM5_Capture;
        Cnt_TIM5_Update = 0;

        TIM_ClearITPendingBit(TIM5, TIM_IT_CC1);
    }

    if(TIM_GetITStatus(TIM5, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM5, TIM_IT_Update);

        Cnt_TIM5_Update++;
    }
}

float Angle_Get_Left(void)
{
    return Encoder_Left * 14209.5 * 1e-6;
}

float Omega_Get_Left(void)
{
    uint16_t Counter_Now = TIM_GetCounter(TIM4);
    uint32_t Temp = (uint32_t)Counter_Now+(uint32_t)65536*Cnt_TIM4_Update-CH1_TIM4_Capture;
    if(Temp > Time_Diff_Left)
    {
        Speed_Left = 14209.5 / Temp * Direction_Left;
    }
    else
    {
        Speed_Left = 14209.5 / Time_Diff_Left * Direction_Left;
    }
    return Speed_Left;
}

float Angle_Get_Right(void)
{
    return Encoder_Right * 14209.5 * 1e-6;
}

float Omega_Get_Right(void)
{
    uint16_t Counter_Now = TIM_GetCounter(TIM5);
    uint32_t Temp = (uint32_t)Counter_Now+(uint32_t)65536*Cnt_TIM5_Update-CH1_TIM5_Capture;
    if(Temp > Time_Diff_Right)
    {
        Speed_Right = 14209.5 / Temp * Direction_Right;
    }
    else
    {
        Speed_Right = 14209.5 / Time_Diff_Right * Direction_Right;
    }
    return Speed_Right;
}
