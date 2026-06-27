#include "DM_MotorHandler.h"
#include "M3508Handler.h"
#include "Hipnuc.h"
#include "Judging_System_Handler.h"

#define VKp 0.0f
#define VKi 0.0f
#define VKd 1.775f

//#define VKr	1.5f
//#define VKp 0.8f
//#define VKi 0.0005f
//#define VKd 0.0f
//#define PKp 0.054f
//#define PKi 0.0f
//#define Pkd	0.00f

//#define VKp 0.00374999992f
//#define VKi 0.00200000009f
//#define VKd 0.0f

#define PKp 0.09255f
#define PKi 0.0f
#define Pkd	0.4f

#define DEAD_ZONE 0.5f

DM_J6006_Handle_t DM_J6006;
extern Steering_Handle_t SteeringHandle[4];
extern Hipnuc_data_t Hip;
extern judg_sys_handle_t JudgSys;

typedef void (*DM_Motor_Reso_Fun)(DM_Motor_Handle_t *dm,uint8_t *can_rx_buf);

bool DM_J6006_Init(DM_J6006_Handle_t *dm_j6006)
{
	if(dm_j6006 == NULL) return false;
	if(!DM_Motor_Init(&dm_j6006->dm)) return false;
	float pid[5] = {PKp,PKi,Pkd,1.0f,15.0f};
	if(!Pid_Handle_Init(&dm_j6006->pid,pid,Pos_Pid))
	{
		return false;
	}
	return true;
}

bool DM_J6006_Modify(DM_J6006_Handle_t *dm_j6006)
{
	if(dm_j6006 == NULL) return false;
//	DM_Motor_Modif_Mode(&dm_j6006->dm,MIT);
//	vTaskDelay(pdMS_TO_TICKS(3));
	
//	DM_Motor_Read_Pmax(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));
//	
//	DM_Motor_Read_Vmax(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));
//	
//	DM_Motor_Read_Imax(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));
	
//	DM_Motor_Read_V_Kp(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));
//	DM_Motor_Read_V_Ki(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));

//	DM_Motor_Write_V_Kp(&dm_j6006->dm,VKp);
//	vTaskDelay(pdMS_TO_TICKS(3));
//	DM_Motor_Write_V_Ki(&dm_j6006->dm,VKi);
//	vTaskDelay(pdMS_TO_TICKS(3));
////	
//	DM_Motor_Write_P_Kp(&dm_j6006->dm,PKp);
//	vTaskDelay(pdMS_TO_TICKS(3));
//	DM_Motor_Write_P_K795i(&dm_j6006->dm,PKi);
//	vTaskDelay(pdMS_TO_TICKS(3));

//	DM_Motor_Write_Current_Position_As_ZeroPoint(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(3));
//	DM_Motor_Store_Register();
//	vTaskDelay(pdMS_TO_TICKS(10));

//	DM_Motor_Write_Current_Position_As_ZeroPoint(&dm_j6006->dm);
//	vTaskDelay(pdMS_TO_TICKS(5));
//	DM_Motor_Store_Register();
//	vTaskDelay(pdMS_TO_TICKS(5));
	
	DM_Motor_Enable(&dm_j6006->dm);
	vTaskDelay(pdMS_TO_TICKS(50));
	return true;
}

void DM_J6006_Agl_LoopControl(DM_J6006_Handle_t *dm_j6006,float real,float exp)
{
	 float target_vel = 0.0f;
	 target_vel = PID_Calculate_Angle(&dm_j6006->pid,real,exp);
//	 DM_Motor_Velovity_Control(&dm_j6006->dm,target_vel);
	DM_Motor_Mit_Control(&dm_j6006->dm,0.0f,target_vel,0.0f,VKd,0.0f);
}

void DM_J6006_Agl_Vel_LoopControl(DM_J6006_Handle_t *dm_j6006,float real,float exp,float vel)
{
	 float target_vel = 0.0f;
	 target_vel = PID_Calculate_Angle(&dm_j6006->pid,real,exp) + vel;
//	 DM_Motor_Mit_Control(&dm_j6006->dm,0.0f,target_vel,0.0f,VKd,0.0f);
	 DM_Motor_Mit_Control(&dm_j6006->dm,0.0f,target_vel,0.0f,VKd,0.0f);
}

void DM_Motor_Reso_Data(DM_Motor_Handle_t *dm,uint8_t *can_rx_buf)
{
	DM_Motor_Reso_Fun fun[Recv_Count] = {DM_Motor_RecvData,DM_Motor_Recv_Mode,
		                                 DM_Motor_Recv_Pmax,DM_Motor_Recv_Vmax,
		                                 DM_Motor_Recv_Imax,DM_Motor_Recv_CurPos,
		                                 DM_Motor_Recv_OutPos,DM_Motor_Recv_V_Kp,
										 DM_Motor_Recv_V_Ki,DM_Motor_Recv_P_Kp,
										 DM_Motor_Recv_P_Ki};
	fun[dm->recv_type](dm,can_rx_buf);
}

bool Gimbal_Control(DM_J6006_Handle_t *dm_j6006,int16_t speed,uint8_t rc_sw,float angle_diff,bool auto_flag)
{
	if(dm_j6006 == NULL) return false;
	static bool Gimbal_Status = false;

	if(JudgSys.sys.robot_status.power_management_gimbal_output == false)
	{
		if(Gimbal_Status == true)
		{
			Gimbal_Status = false;
			PID_Clear(&dm_j6006->pid);
			return false;
		}else
		{
			return false;
		}
	}else
	{
		if(Gimbal_Status == false)
		{
			Gimbal_Status = true;
			return true;
		}
	}

	if(DM_J6006.dm.status == 0)
	{
		DM_J6006_Modify(&DM_J6006);
		return false;
	}else if(DM_J6006.dm.status == 1)
	{
		static float pos = 0.0f;
		
//		/*×ÔÃéËÀÇø*/
//		float auto_angle;
//		arm_abs_f32(&angle_diff,&auto_angle,1);
//		if(auto_angle <= DEAD_ZONE) angle_diff = 0;

		pos = auto_flag == true ? -Hip.yaw + angle_diff : pos + speed / 200.0f; 

		float ChaVel = -wmag_cal(&SteeringHandle[0]) * 0.0018181818181818f;
		if(pos > 180.0f)
		{
			pos -= 360.0f;
		}else if(pos < -180.0f)
		{
			pos += 360.0f;
		}

//		if(sw == 1)
//		{
//			pos = 0.0f;
//		}else
//		{
//			pos = 90.0f;
//		}

		switch(rc_sw)
		{
		//	case 0:DM_J6006_Agl_Vel_LoopControl(dm_j6006,-Hip.yaw,pos,ChaVel);
		//	break;
			case 0:DM_J6006_Agl_Vel_LoopControl(dm_j6006,dm_j6006->dm.Position,pos,ChaVel); 
			break;
			case 1:DM_J6006_Agl_Vel_LoopControl(dm_j6006,-Hip.yaw,pos,ChaVel);
			break;
			case 2:DM_J6006_Agl_Vel_LoopControl(dm_j6006,-Hip.yaw,pos,ChaVel);
			break;
		}
		return true;
	}else 
	{
		DM_Motor_Clear_Error(&dm_j6006->dm);
		return false;
	}
}

