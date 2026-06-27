/**
  ****************************(C) COPYRIGHT 2025 征途****************************
  * @file       Remote.c/h
  * @brief      这里是英雄机器人的遥控器数据接收文件
  *             This is the remote control data receiving file for the hero robot
  * @note       
  * @history
  *  Version    Date               Author      			    Modification
  *  V1.1.0     May-13-2025      LinRuiYuan  	 			  	遥控器数据解析
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2025 征途****************************
  */
	
#include "Remote.h"

#define Remote_Max_Value 660
#define Remote_Middle_Value 0
#define Remote_Min_Value -660

extern osThreadId_t RemoteTaskHandle;
uint8_t Remote_Buffer[2][Remote_Buffer_Size];

//uint8_t Remote_Data[Remote_Data_Size]; /*接收遥控器数据数组*/

/*遥控器初始化*/
void Remote_Init(Remote_Channel *rc)
{
	/*初始化摇杆为中值*/
	Uart_Manager_Init(&huart5,RemoteTaskHandle,&(rc->uart_maneger),&Remote_Buffer[0][0],Remote_Buffer_Size,Remote_Over_Time);
	rc->ch0 = Remote_Middle_Value;	
	rc->ch1 = Remote_Middle_Value;
	rc->ch2 = Remote_Middle_Value;
	rc->ch3 = Remote_Middle_Value;
	rc->ch4 = Remote_Middle_Value;
	rc->s1 = 0;
	rc->s2 = 0;
//	HAL_UART_Receive_DMA(&huart5,Remote_Data,sizeof(Remote_Data));
	
//	HAL_UARTEx_ReceiveToIdle_DMA(&huart5,Remote_Data,sizeof(Remote_Data));	/*开启DMA空闲中断*/
//		 HAL_UARTEx_ReceiveToIdle_DMA(&huart1,uart1_buffer,sizeof(uart1_buffer));
//	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
//		 HAL_UARTEx_ReceiveToIdle_DMA(&huart6,uart6_buffer,sizeof(uart6_buffer));
//	__HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);
}

void Remote_Reset(Remote_Channel *rc)
{
	rc->ch0 = Remote_Middle_Value;
	rc->ch1 = Remote_Middle_Value;
	rc->ch2 = Remote_Middle_Value;
	rc->ch3 = Remote_Middle_Value;
	rc->ch4 = Remote_Middle_Value;
	rc->s1 = 0;
	rc->s2 = 0;
}

/*遥控器数据解析*/
bool Remote_Data_Resolving(Remote_Channel *rc)
{
		if(rc == NULL || rc->uart_maneger.double_buffer.buffer_addr == NULL)return false;
		
		unsigned long current_time = xTaskGetTickCount();
		if(current_time - rc->uart_maneger.last_update_time >= Remote_Over_Time)
		{
			Remote_Reset(rc);
			return false;
		}
		uint8_t *ready_buffer = rc->uart_maneger.double_buffer.get_ready_buffer(&rc->uart_maneger.double_buffer);

		/*摇杆数据解析*/
		rc->ch0 = (((int16_t)(ready_buffer[0] 			| ready_buffer[1] << 8)) & 0x07FF) - 1024;
		rc->ch1 = (((int16_t)(ready_buffer[1] >> 3  | ready_buffer[2] << 5)) & 0x07FF) -1024;
		rc->ch2 = (((int16_t)(ready_buffer[2] >> 6  | ready_buffer[3] << 2) | ready_buffer[4] << 10) & 0x07FF) - 1024;
		rc->ch3 = (((int16_t)(ready_buffer[4] >> 1  | ready_buffer[5] << 7)) & 0x07FF) - 1024;
		rc->ch4 = (((int16_t)(ready_buffer[16]) 		|(ready_buffer[17]<<8))&0x07ff) - 1024;
		rc->ch4 = -rc->ch4;
		/*拨盘数据解析*/
		rc->s1 = (ready_buffer[5] >> 4 & 0x000C) >> 2;
		rc->s2 = (ready_buffer[5] >> 4 & 0x0003);
		if(!Release_Buffer(&rc->uart_maneger)) return false;
		return true;
		/**遥控器数据
		*通道0(右侧拨杆左右杆量):-660 - 660        向右为正，向左为负
		*通道1(右侧拨杆前后杆量):-660 - 660        向上为正，向下为负
		*通道2(左侧拨杆左右杆量):-660 - 660         向右为正，向左为负
		*通道3(左侧拨杆前后杆量):-660 - 660					向上为正，向下为负
		*通道4(左上角滚轮量)    :-660 - 660					左拨为正，右拨为负
		*三位开关s1(右侧拨杆)   :  1  -  3          GPS(上):1   ATTI(中):3   ATTI(下):2
		*三位开关s2(左侧拨杆)   :  1  -  3          OFF(上):1   CL(中):3     HL(下):2
		*/
}

//uint16_t size = 0;

///*遥控器数据中断回调函数*/
//void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
//{
//	if(huart->Instance == UART5)
//	{
//		size = Size;
//		Remote_Data_Resolving(&RC,Remote_Data);
//		/*重新开启DMA空闲中断*/
//		
//		HAL_UARTEx_ReceiveToIdle_DMA(&huart5,Remote_Data,36);	
//	}
//	/*从串口助手发送信息给CAN转485模块，用于检查模块连接是否正常*/
////	if(huart->Instance == USART1)
////	{
////		HAL_UART_Transmit_DMA(&huart6,uart1_buffer,sizeof(uart1_buffer));
////		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,uart1_buffer,sizeof(uart1_buffer));
////		__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
////	}
////	if(huart->Instance == USART6)
////	{
////		HAL_UART_Transmit_DMA(&huart1,uart6_buffer,sizeof(uart6_buffer));
////		HAL_UARTEx_ReceiveToIdle_DMA(&huart6,uart6_buffer,sizeof(uart6_buffer));
////		__HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);
////	}
//}
