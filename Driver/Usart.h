#ifndef __USART_H
#define __USART_H

#include "stm32f10x.h"
#include "stdio.h"

void Usart_To_PC_Init(void);
void SendByte_To_PC(uint8_t Byte);
int fputc(int ch, FILE *f);

#endif
