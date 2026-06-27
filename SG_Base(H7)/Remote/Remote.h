#ifndef REMOTE_H
#define REMOTE_H

#include "string.h"
#include "Double_Buffer.h"
#include "usart.h"

#define Remote_Buffer_Size 18
#define Remote_Over_Time	50

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern uint8_t Remote_Buffer[2][Remote_Buffer_Size];

typedef struct 
{
		Uart_Manager_t uart_maneger;
    int16_t ch0;   /*”““°∏ÀX÷·*/
    int16_t ch1;   /*”““°∏ÀY÷·*/
    int16_t ch2;   /*◊Û“°∏ÀX÷·*/
    int16_t ch3;   /*◊Û“°∏ÀY÷·*/
		int16_t ch4;   /*πˆ¬÷*/
    uint8_t s1;    /*◊Û≤‡≤¶∏À*/
    uint8_t s2;    /*”“≤‡≤¶∏À*/
}Remote_Channel;

void Remote_Init(Remote_Channel *rc);
void Remote_Reset(Remote_Channel *rc);
bool Remote_Data_Resolving(Remote_Channel *rc);
#endif