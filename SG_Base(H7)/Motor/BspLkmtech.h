/**
 * @file: BspLkmtech.h
 * @author: linruiyuan
 * @date: 2025-10-23
 * @version: 1.0
 * @description: Lkmtech电机驱动板头文件
 *               定义电机控制的数据结构、枚举类型和函数接口
 */

#ifndef BSPLKMTECH_H
#define BSPLKMTECH_H

#include "stdlib.h"
#include "stdint.h"
#include "stdbool.h"

/**
 * @brief 接收数据类型枚举
 * @description 定义从电机接收的不同数据类型的标识
 */
typedef enum
{
    recv_state1 = 0,       ///< 电机状态1数据：温度、电压、电流、状态等
    recv_state2,           ///< 电机状态2数据：温度、转矩电流、速度、编码器等
    recv_break,            ///< 刹车状态数据
    recv_encoder,          ///< 编码器数据：编码器值、原始值、速度
    recv_circle_angle,     ///< 单圈角度数据
    recv_multi_angle,      ///< 多圈角度数据
		recv_torquelimit,
	  recv_accellimit,
	  recv_speedlimit,
	  recv_type_count       ///< 接收类型总数，用于边界检查
} Recv_Type;

/**
 * @brief 刹车状态枚举
 * @description 定义刹车的控制状态和读取状态
 */
typedef enum
{
    Break_Open = 0,        ///< 打开刹车
    Break_Close,           ///< 关闭刹车
    Read_Break_State       ///< 读取刹车状态
} Break_State_t;

/**
 * @brief 电机状态结构体
 * @description 存储电机的运行状态信息
 */
typedef struct
{
    int8_t Temperature;    ///< 电机温度，单位：摄氏度
    uint8_t MotorState;    ///< 电机运行状态
    uint8_t ErrorState;    ///< 电机错误状态
    uint8_t BreakState;    ///< 刹车状态
} Lkmtech_State_t;

/**
 * @brief 电机电气参数结构体
 * @description 存储电机的电气测量参数
 */
typedef struct
{
    int16_t Voltage;       ///< 电压值，单位：mV
    int16_t Current;       ///< 电流值，单位：mA
    int16_t TorqueCurrent; ///< 转矩电流值，单位：mA
} Lkmtech_Electric_t;

/**
 * @brief 编码器参数结构体
 * @description 存储编码器相关的测量参数
 */
typedef struct
{
    uint16_t Encoder;      ///< 编码器值（处理后）
    uint16_t EncoderRaw;   ///< 原始编码器值
    uint16_t EncoderOffset;///< 编码器偏移量
    int16_t Velocity;      ///< 速度值，单位：RPM
    uint32_t CircleAngle;  ///< 单圈角度，单位：0.01度
    int64_t MultiAngle;    ///< 多圈角度，单位：0.01度
} Lkmtech_Encoder_t;

typedef struct
{
	int16_t torquelimit;
	int32_t accellimit;
	int32_t speedlimit;
}Lkmtech_Limit_t;

/**
 * @brief Lkmtech电机控制句柄结构体
 * @description 电机控制的完整上下文，包含所有状态和数据
 */
typedef struct
{
    Lkmtech_State_t    *state;           ///< 指向电机状态数据的指针
    Lkmtech_Electric_t *electric;        ///< 指向电气参数数据的指针
    Lkmtech_Encoder_t  *encoder;         ///< 指向编码器参数数据的指针
  	Lkmtech_Limit_t			*limit;
    Recv_Type *current_recv_type;        ///< 指向当前接收数据类型的指针
} Lkmtech_Handle_t;



/**
 * @brief 全局当前接收类型变量
 * @description 用于标识当前正在接收的数据类型
 */
extern Recv_Type current_recv_type;

/****************************** 函数声明 ******************************/

/**
 * @brief 初始化函数
 */
Lkmtech_Handle_t* Lkmtech_Handle_Init(void);

/****************************** 发送函数 ******************************/

/* 电机状态控制函数 */
void Lkmtech_Read_Motor_State1(Recv_Type *recv_type);
void Lkmtech_Clear_Motor_Error(void);
void Lkmtech_Read_Motor_State2(Recv_Type *recv_type);
void Lkmtech_Close_Motor(void);
void Lkmtech_Open_Motor(void);
void Lkmtech_Stop_Motor(void);
void Lkmtech_Break_Control(Break_State_t state, Recv_Type *recv_type);

/* 电机控制模式函数 */
void Lkmtech_Open_Loop_Control(int8_t txdata[2], Recv_Type *recv_type);
void Lkmtech_Torque_Loop_Control(int8_t txdata[2], Recv_Type *recv_type);
void Lkmtech_Speed_Loop_Control1(int8_t txdata[4], Recv_Type *recv_type);
void Lkmtech_Speed_Loop_Control2(int8_t txdata[6], Recv_Type *recv_type);
void Lkmtech_Multi_Position_Closed_Loop1(int8_t txdata[4], Recv_Type *recv_type);
void Lkmtech_Multi_Position_Closed_Loop2(uint8_t MaxSpeed[2], int16_t txdata[4], Recv_Type *recv_type);
void Lkmtech_Single_Position_Closed_Loop1(bool Dirction, uint8_t txdata[4], Recv_Type *recv_type);
void Lkmtech_Single_Position_Closed_Loop2(bool Dirction, uint8_t MaxSpeed[2], uint8_t txdata[4], Recv_Type *recv_type);
void Lkmtech_AngleCrement_Closed_Loop1(int8_t txdata[4], Recv_Type *recv_type);
void Lkmtech_AngleCrement_Closed_Loop2(uint8_t MaxSpeed[2], int8_t txdata[4], Recv_Type *recv_type);

/* 参数读写函数 */
void Lkmtech_Read_Control_Para(uint8_t Control_Paramenter_Index);
void Lkmtech_Read_Encoder(Recv_Type *recv_type);
void Lkmtech_Write_EncoderOffset(uint8_t EncoderOffset[2]);
void Lkmtech_Write_Current_Position_As_ZeroPoint(void);
void Lkmtech_Read_Multi_Angle(Recv_Type *recv_type);
void Lkmtech_Read_Circle_Angle(Recv_Type *recv_type);
void Lkmtech_Set_Multi_Angle_To_Current_Position(int8_t MotorAngle[4]);
void Lkmtech_Read_TorqueLimit(Recv_Type *recv_type);
void Lkmtech_Read_AccelLimit(Recv_Type *recv_type);
void Lkmtech_Read_SpeedLimit(Recv_Type *recv_type);
void Lkmtech_Read_Encoder(Recv_Type *recv_type);

/****************************** 接收函数 ******************************/

/* 数据接收处理函数 */
void Lkmtech_Recv_Motor_State1(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_Motor_State2(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_Break_State(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_Encoder(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_Circle_Angle(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_Multi_Angle(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_TorqueLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_AccelLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);
void Lkmtech_Recv_SpeedLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);

#endif /* BSPLKMTECH_H */