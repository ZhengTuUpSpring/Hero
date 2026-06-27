#ifndef DM_MOTORHANDLER_H
#define DM_MOTORHANDLER_H

#include "DM_Motor_bsp.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "PID.h"

typedef struct 
{
    DM_Motor_Handle_t dm;
    Pid_t pid;
}DM_J6006_Handle_t;

bool DM_J6006_Init(DM_J6006_Handle_t *dm_j6006);
bool DM_J6006_Modify(DM_J6006_Handle_t *dm_j6006);
void DM_Motor_Reso_Data(DM_Motor_Handle_t *dm,uint8_t *can_rx_buf);
void DM_J6006_Agl_LoopControl(DM_J6006_Handle_t *dm_j6006,float real,float angle);
bool Gimbal_Control(DM_J6006_Handle_t *dm_j6006,int16_t speed,uint8_t sw,float angle_diff,bool auto_flag);
#endif