#include "stm32f10x.h"
#include "JY61P.h"

volatile uint8_t JY61P_Data[40];//0-10为加速度 11-21为角速度 22-32为角度，多设置防止数组越界
volatile uint16_t P_JY61P_Data = 0;//JY60_Data数组当前指针位置
volatile uint8_t JY61P_RxFlag = 0;

const float g = 9.8;
//    加速度       角速度     翻滚角 俯仰角 偏航角
float Ax, Ay, Az, Wx, Wy, Wz, Roll, Pitch, Yaw;

//PA2->Tx  PA3->Rx
void Usart_To_JY61P_Init(void)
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
    USART_InitStructure.USART_BaudRate = 230400;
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

    for(int i=0; i<=39; i++) JY61P_Data[i] = 0;//清零数组

    USART_Cmd(USART2, ENABLE);
}

void USART2_IRQHandler(void)
{
	if(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == SET)
	{
		USART_ClearITPendingBit(USART2, USART_IT_RXNE);

		JY61P_Data[P_JY61P_Data++] = USART_ReceiveData(USART2);
		if(P_JY61P_Data >= 33)
		{
			JY61P_RxFlag = 1;
			P_JY61P_Data = 0;
		}
	}
}

void JY61P_Data_Proc(void)
{
	if(JY61P_RxFlag == 0) return;
	JY61P_RxFlag = 0;
	
	Ax = (short)( ((short)JY61P_Data[3]<<8) | JY61P_Data[2] )/32768.0*16*g;
	Ay = (short)( ((short)JY61P_Data[5]<<8) | JY61P_Data[4] )/32768.0*16*g;
	Az = (short)( ((short)JY61P_Data[7]<<8) | JY61P_Data[6] )/32768.0*16*g;

	Wx = (short)( ((short)JY61P_Data[14]<<8) | JY61P_Data[13] )/32768.0*2000;
	Wy = (short)( ((short)JY61P_Data[16]<<8) | JY61P_Data[15] )/32768.0*2000;
	Wz = (short)( ((short)JY61P_Data[18]<<8) | JY61P_Data[17] )/32768.0*2000;

	Roll = (short)( ((short)JY61P_Data[25]<<8) | JY61P_Data[24] )/32768.0*180;
	Pitch = (short)( ((short)JY61P_Data[27]<<8) | JY61P_Data[26] )/32768.0*180;
	Yaw = (short)( ((short)JY61P_Data[29]<<8) | JY61P_Data[28] )/32768.0*180;
}
