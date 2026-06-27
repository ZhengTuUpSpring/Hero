#ifndef LKMTECHHANDLER_H
#define LKMTECHHANDLER_H

#include "BspLkmtech.h"


void Lkmtech_Init(void);
void Lkmtech_Recv_Data( Lkmtech_Handle_t *lkmtech,uint8_t Can_Rx_Buf[8]);
void Lkmtech_Reset_Receive_State(Lkmtech_Handle_t *lkmtech);

#endif