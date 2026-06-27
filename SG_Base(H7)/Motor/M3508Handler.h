#ifndef M3508Handler_H
#define M3508Handler_H

#include "BspM3508.h"
#include "MyTaskHandler.h"

//#define Power_Meter
#define POWER_Limit
#define POWER_Control

typedef struct
{
  float mag;
  float angle;
	float wheel;
	float yaw;
	int16_t wheel_cmd;
	int16_t yaw_cmd;
}Forecast_Steer_t;


bool M3508_Init(Steering_Handle_t *steering);
float wmag_cal(Steering_Handle_t *steering);
bool Chassis_Control(Steering_Handle_t *steering,float x_mag,float y_mag,float w_mag,
					bool mode,uint8_t rc_sw,bool key_sw,float angle);

#endif