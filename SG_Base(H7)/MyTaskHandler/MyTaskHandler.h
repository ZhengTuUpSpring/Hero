#ifndef MYTASKHANDLER_H
#define MYTASKHANDLER_H

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "event_groups.h"
#include "arm_math.h"
#include "FDCANHandler.h"
#include "M3508Handler.h"
#include "usart.h"
#include "LkmtechHandler.h"
#include "Remote.h"
#include "Hipnuc.h" 
#include "Double_Buffer.h"
#include "Power_Model_Rls.h"
#include "VTM03.h"
#include "DM_MotorHandler.h"
#include "Hipnuc.h"
#include "Auto_Launch.h"

#define SterringLeftFront_Event_Bit  0B00000001
#define SterringRightFront_Event_Bit 0B00000010
#define SterringRightRear_Event_Bit  0B00000100
#define SterringLeftRear_Event_Bit   0B00001000

#define Sterring_Event_Bit	         0B00001111

void MyTaskInit(void);

#endif