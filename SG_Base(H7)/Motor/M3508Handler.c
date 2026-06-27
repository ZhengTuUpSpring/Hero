#include "M3508Handler.h"
#include "MyTaskHandler.h"
#include "usart.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"
#include "Power_Control.h"
#include "Judging_System_Handler.h"

#define SQRT2_OVER_2 0.70710678118
#define OuterRing_Repeat_Time 15
#define Wheel_Speed_Scale_Factor 8.0f

#define Mp	10.0f
#define Mi  0.1f
#define Md  4.0f

#define Yip 16.0f
#define Yii	0.45f
#define Yid 3.5f
#define Yep	25.0f
#define Yei	0.00f
#define Yed	0.0f

#define ChaP 25.0f
#define ChaI 0.0f
#define ChaD 0.0f

extern osEventFlagsId_t ChassisInfoHandle;
extern Chassis_Power_Modul_t Chassis_Power_Modul;
extern DM_J6006_Handle_t DM_J6006;
extern Hipnuc_data_t Hip;
extern judg_sys_handle_t JudgSys;

Pid_t ChassisPid = {0};

static inline void NormalizeAngle(Forecast_Steer_t *singleStreeing,SteerYawAxis_t *yawaxis)
{
	float Angle_Diff = singleStreeing->angle - yawaxis->yaw.Angle;
	
	if(Angle_Diff >= 90.0f) 
	{
		singleStreeing->angle -= 180.0f;
		singleStreeing->mag = -singleStreeing->mag;
		if(singleStreeing->angle - yawaxis->yaw.Angle >= 90.0f)
		{
			singleStreeing->angle -= 180.0f;
			singleStreeing->mag = -singleStreeing->mag;
		}
	}else if(Angle_Diff <= -90.0f)
	{
		singleStreeing->angle += 180.0f;
		singleStreeing->mag = -singleStreeing->mag;
		if(singleStreeing->angle - yawaxis->yaw.Angle <= -90.0f)
		{
			singleStreeing->angle += 180.0f;
			singleStreeing->mag = -singleStreeing->mag;
		}
	}
}

bool M3508_Init(Steering_Handle_t *steering)
{
	float Mpid[5] = {Mp,Mi,Md,10000.0f,14000.0f};
	
	float Yipid[5] = {Yip,Yii,Yid,12000.0f,12000.0f};
	float Yepid[5] = {Yep,Yei,Yed,5000.0f,5000.0f};

	float Chapid[5] = {ChaP,ChaI,ChaD,5000.0f,5000.0f};

	for(uint8_t i = 0;i<4;i++)
	{
		if(Steering_Handle_Init(&steering[i],Mpid,Yipid,Yepid,Inc_Pid,Inc_Pid,Pos_Pid,OuterRing_Repeat_Time) == false) return false;
	}

	Pid_Handle_Init(&ChassisPid,Chapid,Pos_Pid);

	return true;
}

static inline float YawAxis_Cal(float exp,SteerYawAxis_t *yawaxis)
{
	exp = fmod(exp,360.0f);
	exp = exp < 0.0f ? exp + 360.0f : exp;
	if(yawaxis->i == OuterRing_Repeat_Time)
	{
		PID_Calculate_Angle(&yawaxis->extpid,yawaxis->yaw.Angle,exp);
		yawaxis->i = 0;
	}else yawaxis->i++;
	return PID_Calculate(&yawaxis->inspid,yawaxis->yaw.Velocity,yawaxis->extpid.Tout);
}

static inline float Wheel_Cal(float exp,M3508_SinRing_t *wheel)
{
	return PID_Calculate(&wheel->pid,wheel->m3508.Velocity,exp);
}

float wmag_cal(Steering_Handle_t *steering)
{
	if(steering == NULL) return 0.0f;
	
	float w[4];
	float angle[4];
	angle[0] = steering[0].yawaxis.yaw.Angle / 180.0f * PI - PI * 3.0f/4.0f;
	angle[1] = steering[1].yawaxis.yaw.Angle / 180.0f * PI + PI * 3.0f/4.0f;
	angle[2] = steering[2].yawaxis.yaw.Angle / 180.0f * PI - PI * 3.0f/4.0f;
	angle[3] = steering[3].yawaxis.yaw.Angle / 180.0f * PI + PI * 3.0f/4.0f;

	for(uint8_t i = 0;i < 4;i++)
	{
		w[i] = steering[i].wheel.m3508.Velocity * arm_cos_f32(angle[i]);
	}
	return (w[0]+w[1]+w[2]+w[3])/4.0f;
}

bool Chassis_Control(Steering_Handle_t *steering,float x_mag,float y_mag,float w_mag,
										 bool mode,uint8_t rc_sw,bool key_sw,float angle)
{
	static bool Chassis_Status = false;
	if(JudgSys.sys.robot_status.power_management_chassis_output == false)
	{
		if (Chassis_Status == true)
		{
			for(uint8_t i = 0;i<4;i++)
			{
				PID_Clear(&steering[i].wheel.pid);
				PID_Clear(&steering[i].yawaxis.inspid);
				PID_Clear(&steering[i].yawaxis.extpid);
			}
			PID_Clear(&ChassisPid);
			Chassis_Status = false;
			return false;
		}else
		{
			return false;
		}
	}else
	{
		if(Chassis_Status == false)
		{
			Chassis_Status = true;
			vTaskDelay(pdMS_TO_TICKS(100));
			return true;
		}
	}

	#if defined Power_Meter
	SuperCap_Modify(&Chassis_Power_Modul,POWER_METER);
	#elif defined POWER_Control
	SuperCap_Modify(&Chassis_Power_Modul,POWER_CONTROL);
	#endif
	
	for(uint8_t i = 0;i<4;i++)
	{
		if(&steering[i] == NULL)return false;
	}
	float x,y;
//	if(sw == 2)
//	{
//		angle += 18.0f;
//		if(angle > 180.0f)
//		{
//			angle -= 360.0f;
//		}else if(angle < -180.0f)
//		{
//			angle += 360.0f;
//		}
//	}
	float cha_wamg = wmag_cal(&steering[0]);
	
	angle = (angle + cha_wamg * 0.00545454545f) * PI / 180.0f;

	if(mode == false)
	{
		switch(rc_sw)
		{
			case 0 : x = x_mag;
							 y = y_mag;
			break;
			case 1 : 
							 x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
							 y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
							 // x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
							 // y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
							 w_mag = PID_Calculate_Angle(&ChassisPid,-DM_J6006.dm.Position,0.0f);
			break;
			case 2 : x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
							 y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
							 w_mag = 480.0f;
			break;
		}
	}else
	{
		if(key_sw == false)
		{
			 x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
			 y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
			// x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
			// y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
			 w_mag = PID_Calculate_Angle(&ChassisPid,-DM_J6006.dm.Position,0.0f);
		}else
		{
			x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
 			y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
 			w_mag = 480.0f;
		}
	}

	uint8_t ChassisBuf[16] = {0};
	Power_t power[4];

	Forecast_Steer_t forecast_steer[4] = {0};

	arm_sqrt_f32(((x + w_mag * SQRT2_OVER_2)*(x + w_mag * SQRT2_OVER_2) + (y + w_mag * SQRT2_OVER_2)*(y + w_mag * SQRT2_OVER_2)),&forecast_steer[0].mag);
	arm_sqrt_f32(((x + w_mag * SQRT2_OVER_2)*(x + w_mag * SQRT2_OVER_2) + (y - w_mag * SQRT2_OVER_2)*(y - w_mag * SQRT2_OVER_2)),&forecast_steer[1].mag);
	arm_sqrt_f32(((x - w_mag * SQRT2_OVER_2)*(x - w_mag * SQRT2_OVER_2) + (y - w_mag * SQRT2_OVER_2)*(y - w_mag * SQRT2_OVER_2)),&forecast_steer[2].mag);
	arm_sqrt_f32(((x - w_mag * SQRT2_OVER_2)*(x - w_mag * SQRT2_OVER_2) + (y + w_mag * SQRT2_OVER_2)*(y + w_mag * SQRT2_OVER_2)),&forecast_steer[3].mag);
		
//	arm_sqrt_f32(((x + w_mag)*(x + w_mag) + (y + w_mag)*(y + w_mag)),&forecast_steer[0].mag);
//	arm_sqrt_f32(((x + w_mag)*(x + w_mag) + (y - w_mag)*(y - w_mag)),&forecast_steer[1].mag);
//	arm_sqrt_f32(((x - w_mag)*(x - w_mag) + (y - w_mag)*(y - w_mag)),&forecast_steer[2].mag);
//	arm_sqrt_f32(((x - w_mag)*(x - w_mag) + (y + w_mag)*(y + w_mag)),&forecast_steer[3].mag);

	forecast_steer[0].angle = (atan2f((-x + y),( x + y + w_mag)) * 180.0f / PI) - 45.0f;
	forecast_steer[1].angle = (atan2f(( x + y),( x - y + w_mag)) * 180.0f / PI) + 45.0f;
	forecast_steer[2].angle = (atan2f(( x - y),(-x - y + w_mag)) * 180.0f / PI) - 45.0f;
	forecast_steer[3].angle = (atan2f((-x - y),(-x + y + w_mag)) * 180.0f / PI) + 45.0f;

//	if(sw == 1)
//	{
//			forecast_steer[0].mag = 0.0f;
//			forecast_steer[1].mag = 0.0f;
//			forecast_steer[2].mag = 0.0f;
//			forecast_steer[3].mag = 0.0f;
//	}else
//	{
//		forecast_steer[0].mag = 1000.0f;
//		forecast_steer[1].mag = 0.0f;
//		forecast_steer[2].mag = 0.0f;
//		forecast_steer[3].mag = 0.0f;
//	}

	float wheel_power = 0.0f;
	float yaw_power = 0.0f;
	
	for(uint8_t i = 0;i<4;i++)
	{
		NormalizeAngle(&forecast_steer[i],&steering[i].yawaxis); 

//		forecast_steer[i].wheel = Wheel_Cal(-forecast_steer[i].mag,SteeringHandle[i]->wheel);
		forecast_steer[i].wheel = Wheel_Cal(-Wheel_Speed_Scale_Factor*forecast_steer[i].mag,&steering[i].wheel);

		forecast_steer[i].yaw = YawAxis_Cal(forecast_steer[i].angle ,&steering[i].yawaxis);
//		forecast_steer[i].yaw = PID_Calculate(SteeringHandle[i]->yawaxis->inspid,SteeringHandle[i]->yawaxis->yaw->Velocity,forecast_steer[i].angle);

		power[i] = Forecast_Power_Cal(&Chassis_Power_Modul,&(steering[i]),&forecast_steer[i]);

		wheel_power += power[i].wheel_power;
		yaw_power += power[i].yaw_power;
	}

	Chassis_Power_Modul.wheel.pre_chassis_power = wheel_power;
	Chassis_Power_Modul.yaw.pre_chassis_power = yaw_power;

	#if defined(POWER_Limit)
	if(Chassis_Power_Modul.wheel.pre_chassis_power + Chassis_Power_Modul.yaw.pre_chassis_power > Max_Power - Chassis_Power_Modul.supercap_power - 5.0f)
	{
		Power_Control(&Chassis_Power_Modul,&steering[0],&forecast_steer[0],power);
	}
	#endif
	
	float avaible_power = Max_Power - (Chassis_Power_Modul.wheel.pre_chassis_power + Chassis_Power_Modul.yaw.pre_chassis_power);
	uint32_t Chassis_Power;     
	memcpy(&Chassis_Power,&avaible_power,sizeof(float));
	
	for(uint8_t i = 0; i < 4; i++)
	{
		forecast_steer[i].wheel_cmd = (int16_t)forecast_steer[i].wheel;
		forecast_steer[i].yaw_cmd   = (int16_t)forecast_steer[i].yaw;
	}

	for(uint8_t i = 0; i < 4; i++)
	{
		ChassisBuf[2 * i]     = (uint8_t)(forecast_steer[i].wheel_cmd >> 8);
		ChassisBuf[2 * i + 1] = (uint8_t)(forecast_steer[i].wheel_cmd & 0xFF);
		ChassisBuf[8 + 2 * i]     = (uint8_t)(forecast_steer[i].yaw_cmd >> 8);
		ChassisBuf[8 + 2 * i + 1] = (uint8_t)(forecast_steer[i].yaw_cmd & 0xFF);
	}

 	SendSuperCapInstruction((uint8_t *)&Chassis_Power);
	SendChassisInstruction(ChassisBuf);
	return true;
}


