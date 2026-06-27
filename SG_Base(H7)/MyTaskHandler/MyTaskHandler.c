#include "MyTaskHandler.h"
#include "Power_Control.h"
#include "Judging_System_Handler.h"

//#define Uart_Debug

extern osThreadId_t ChassisTaskHandle;
extern osThreadId_t GimbalTaskHandle;
extern osThreadId_t RemoteTaskHandle;
extern osThreadId_t UartTaskHandle;
extern osEventFlagsId_t ChassisInfoHandle;
extern osThreadId_t JudgSysTaskHandle;

uint8_t buffer[100];
Remote_Channel RC; 
VTM_Handle_t VTM;
Hipnuc_data_t Hip;

judg_sys_handle_t JudgSys;
uint8_t JudgSys_Buffer[JUDGSYS_BUFFER_SIZE];

Steering_Handle_t SteeringHandle[4];

Auto_Launch_t Auto;

extern DM_J6006_Handle_t DM_J6006;
extern Chassis_Power_Modul_t Chassis_Power_Modul;

#ifdef Uart_Debug
char uart10_buf[100];
#endif

void MyTaskInit(void)
{
	#ifdef Uart_Debug
	HAL_UARTEx_ReceiveToIdle_DMA(&huart10,(uint8_t *)uart10_buf,sizeof(uart10_buf));
	#endif
	M3508_Init(SteeringHandle);
	DM_J6006_Init(&DM_J6006);
	FDCAN_Init();
	Auto_Launch_Init(&Auto);
	Hipnuc_Init(&Hip);
}

void StartChassisTask(void *argument)
{
	Chassis_Power_Modul_Init(&Chassis_Power_Modul);
	for(;;)
	{
//		xEventGroupWaitBits(ChassisInfoHandle,Sterring_Event_Bit,pdTRUE,pdTRUE,portMAX_DELAY);
		Chassis_Control(SteeringHandle,
										VTM.data.rc_ch3 + VTM.mag.xmag,			     //x
										VTM.data.rc_ch2 + VTM.mag.ymag,			     //y
										VTM.data.rc_pause_button + VTM.mag.wmag,	 //z
										VTM.data_flag.rc_stop_flag,				       //mode
										VTM.data.rc_s1,							   					 //rc_sw
										VTM.data_flag.kb_f_flag,							   //key_sw
										-DM_J6006.dm.Position);
		vTaskDelay(pdMS_TO_TICKS(2));
	}
}

void StartGimbalTask(void *argument)
{
	uint32_t ulBitsToClearOnEntry = 0x00000000;
	uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
	for(;;)
	{
		if(VTM.data_flag.rc_left_key_flag || VTM.data_flag.kb_z_flag)
		{
			Gimbal_Control(&DM_J6006,VTM.data.rc_ch0 + VTM.data.mouse_x,VTM.data.rc_s1,Auto.Yaw,Auto.flag);
		}else
		{
			Gimbal_Control(&DM_J6006,VTM.data.rc_ch0 + VTM.data.mouse_x,VTM.data.rc_s1,0.0f,0.0f);
		}
//		if(DM_J6006.dm.status == 0)
//	  {
//			DM_J6006_Modify(&DM_J6006);
//		}
//		float pos;
//		if(VTM.rc_s1 == 1)
//		{
//			pos = 0.0f;
//		}else
//		{
//			pos = 2.0f;
//		}
//		DM_Motor_Velovity_Control(&DM_J6006.dm,pos);
//		printf("%d\n",VTM.data.mouse_x);
		vTaskDelay(pdMS_TO_TICKS(10));
	}
}

uint8_t VTM_BUFFER[20];
void StartRemoteTask(void *argument)
{
//	Remote_Init(&RC);
	VTM_Handle_Init(&VTM);
	const uint32_t ulBitsToClearOnEntry = 0x00000000;
	const uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
	for(;;)
	{
		xTaskNotifyWait(ulBitsToClearOnEntry,ulBitsToClearOnExit,0,portMAX_DELAY);
		VTM_Recv_Process(&VTM,VTM_BUFFER + 2);
//		Remote_Data_Resolving(&RC);
	}
}

void StartJudgSysTask(void *argument)
{
	judg_sys_handle_t_init(&JudgSys,&huart1,JudgSysTaskHandle,JudgSys_Buffer,JUDGSYS_BUFFER_SIZE);
	const uint32_t ulBitsToClearOnEntry = 0x00000000;
	const uint32_t ulBitsToClearOnExit = 0xFFFFFFFF;
	for(;;)
	{
		xTaskNotifyWait(ulBitsToClearOnEntry,ulBitsToClearOnExit,0,portMAX_DELAY);
		judging_system_data_process(&JudgSys);
	}
}

void StartUartTask(void *argument)
{
	for(;;)
	{
//		printf("%f,%f\n",Chassis_Power_Modul.act_chassis_power,
//		Chassis_Power_Modul.wheel.pre_chassis_power + Chassis_Power_Modul.yaw.pre_chassis_power);
//		printf("%f,%f,%d,%d,%f\n",Chassis_Power_Modul.act_chassis_power,Chassis_Power_Modul.pre_chassis_power,
//															SteeringHandle[0]->wheel->m3508->Velocity,SteeringHandle[0]->wheel->m3508->Current,
//															SteeringHandle[0]->wheel->pid->Tout);
//		printf("%f,%f\n",Chassis_Power_Modul.act_chassis_power,power[3]);
//		printf("%f,%f,%f,%f\n",Chassis_Power_Modul.act_chassis_power,Chassis_Power_Modul.pre_chassis_power,SteeringHandle[3]->yawaxis->yaw->Current*Yaw_T_Coeff,SteeringHandle[3]->yawaxis->yaw->Velocity*Velocity_Constant);
//			printf("%f,%f,%f,%f\n",Chassis_Power_Modul.act_chassis_power,Chassis_Power_Modul.pre_chassis_power,SteeringHandle[3]->wheel->m3508->Current*Wheel_T_Coeff,SteeringHandle[3]->wheel->m3508->Velocity*Velocity_Constant);
		
//		printf("%f,%f\n",DM_J6006.dm.Velocity,pos);
//		printf("%f,%f\n",DM_J6006.ipid->Tout,DM_J6006.dm.Current);
//		printf("%f,%f\n",Hip.yaw,DM_J6006.dm.Position);
//		printf("%d\n",time_diff);
//		float pos = 0.0f;
//		float pos;
//		if(VTM.data.rc_s1 == 1)
//		{
//			pos = 0.0f;
//		}else
//		{
//			pos = 2.0f;
//		}
//  	 printf("%f,%d\n",pos,SteeringHandle[0]->wheel->m3508->Velocity);
//		 printf("%f,%f\n",DM_J6006.dm.Velocity,pos);
//		 printf("%f\n",Chassis_Power_Modul.act_chassis_power);
		printf("%f\n",DM_J6006.dm.Position);
		vTaskDelay(pdMS_TO_TICKS(5));
	}
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef rxheader;
	 if(hfdcan->Instance == FDCAN1)
	 {
			uint8_t FDCAN1_Rx_Buf[20];
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&rxheader,FDCAN1_Rx_Buf);
			BaseType_t pxHigherPriorityTaskWoken = pdFALSE;
			
		  if(rxheader.IdType == FDCAN_STANDARD_ID)
			{
				switch(rxheader.Identifier)
				{
					case SteerLeftFrontId : Steering_Resolving(&SteeringHandle[0],FDCAN1_Rx_Buf);
							 xEventGroupSetBitsFromISR(ChassisInfoHandle,SterringLeftFront_Event_Bit ,&pxHigherPriorityTaskWoken);   
					break;                                                                                             
					case SteerRightFrontId : Steering_Resolving(&SteeringHandle[1],FDCAN1_Rx_Buf);                    
							 xEventGroupSetBitsFromISR(ChassisInfoHandle,SterringRightFront_Event_Bit,&pxHigherPriorityTaskWoken);  
					break;
					case SteerRightRearId : Steering_Resolving(&SteeringHandle[2],FDCAN1_Rx_Buf);
							 xEventGroupSetBitsFromISR(ChassisInfoHandle,SterringRightRear_Event_Bit ,&pxHigherPriorityTaskWoken);
					break;
					case SteerLeftRearId : Steering_Resolving(&SteeringHandle[3],FDCAN1_Rx_Buf);
							 xEventGroupSetBitsFromISR(ChassisInfoHandle,SterringLeftRear_Event_Bit  ,&pxHigherPriorityTaskWoken);
					break;
					default: break;
				}
					portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
			}
	 }else if(hfdcan->Instance == FDCAN2)
	 {
		 uint8_t FDCAN2_Rx_Buf[24] = {0};
		 HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&rxheader,FDCAN2_Rx_Buf);
		 if(rxheader.IdType == FDCAN_STANDARD_ID)
		 {
			 switch(rxheader.Identifier)
			 {
					case SuperCapId : Recv_SuperCap_Data(&Chassis_Power_Modul,FDCAN2_Rx_Buf);
					break;
					case VTMDataId : memcpy(VTM_BUFFER,FDCAN2_Rx_Buf,20);
					 BaseType_t xHigherPriorityTaskWoken = pdFALSE;
					 xTaskNotifyFromISR(RemoteTaskHandle, 
														 0,      
					                   eNoAction, 
					                   &xHigherPriorityTaskWoken);
					 if (xHigherPriorityTaskWoken != pdFALSE) {
					     portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
						 }
					break;
					case VTMOverTimeId : if(FDCAN2_Rx_Buf[0] == 0x3F) VTM_Handle_Init(&VTM);
					break;
					case VTMCrcErrId	 : //if(FDCAN2_Rx_Buf[0] == 0x4F) VTM_Reset(&VTM);
				  	break;
					case HipnucId : Hipnuc_Resolving(&Hip,FDCAN2_Rx_Buf);
					break;
					case AutoLaunchId : Recv_Auto_Message(&Auto,FDCAN2_Rx_Buf);
					break;
			 }
		 }
	 }else if(hfdcan->Instance == FDCAN3)
	 {
		 uint8_t FDCAN3_Rx_Buf[8];
		 HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&rxheader,FDCAN3_Rx_Buf);
		 if(rxheader.IdType == FDCAN_STANDARD_ID)
		 {
				if(rxheader.Identifier == DM_MotorFBId)
				{
					DM_Motor_Reso_Data(&DM_J6006.dm,FDCAN3_Rx_Buf);
//				     if (GimbalTaskHandle != NULL) {
//      				 BaseType_t xHigherPriorityTaskWoken = pdFALSE;
//      				 xTaskNotifyFromISR(GimbalTaskHandle, 
//															0,
//      				                   eNoAction, 
//      				                   &xHigherPriorityTaskWoken);
//      				 if (xHigherPriorityTaskWoken != pdFALSE) {
//      				     portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
//      					 }
//  	  				}
				}
			}
	 }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart->Instance == USART1)
	{
		judgSys_Event_CallBack(&JudgSys,Size); 
	}else if(huart->Instance == UART5)
	{
		Uart_RxEvent_Callback_Handle(&RC.uart_maneger,Size);
	}else if(huart->Instance == USART10)
	{
		#ifdef Uart_Debug
		HAL_UART_Transmit_DMA(&huart7,(uint8_t *)uart10_buf,Size);
		HAL_UART_Transmit_DMA(&huart10,(uint8_t *)uart10_buf,Size);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart10,(uint8_t *)uart10_buf,sizeof(uart10_buf));
		#endif 
	}
}