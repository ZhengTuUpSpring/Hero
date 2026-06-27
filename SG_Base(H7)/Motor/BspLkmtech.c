/**
 * @file: BspLkmtech.c
 * @author: linruiyuan
 * @date: 2025-10-23
 * @version: 1.0
 * @description: Lkmtech电机驱动板底层驱动库
 *               提供CAN通信方式的电机控制接口
 */

#include "BspLkmtech.h"
#include "FDCANHandler.h"

///**
// * @brief 初始化Lkmtech电机控制句柄
// * @return Lkmtech_Handle_t* 初始化完成的电机控制句柄指针
// * @note 该函数会分配所有必要的内存空间并初始化默认值
// */
//Lkmtech_Handle_t* Lkmtech_Handle_Init(void)
//{
//    // 分配主句柄内存
//    Lkmtech_Handle_t *lkmtech = (Lkmtech_Handle_t *)malloc(sizeof(Lkmtech_Handle_t));
//    
//    // 分配各个子结构体内存
//    lkmtech->state = (Lkmtech_State_t *)malloc(sizeof(Lkmtech_State_t));
//    lkmtech->electric = (Lkmtech_Electric_t *)malloc(sizeof(Lkmtech_Electric_t));
//    lkmtech->encoder  = (Lkmtech_Encoder_t *)malloc(sizeof(Lkmtech_Encoder_t));
//    lkmtech->current_recv_type = (Recv_Type *)malloc(sizeof(Recv_Type));
//		lkmtech->limit	=	(Lkmtech_Limit_t *)malloc(sizeof(Lkmtech_Limit_t));
//    
//    // 初始化状态参数
//    lkmtech->state->Temperature = 0;      // 温度初始值
//    lkmtech->state->MotorState = 0;       // 电机状态初始值
//    lkmtech->state->ErrorState = 0;       // 错误状态初始值
//    lkmtech->state->BreakState = 0;       // 刹车状态初始值
//    
//    // 初始化电气参数
//    lkmtech->electric->Voltage = 0;       // 电压初始值
//    lkmtech->electric->Current = 0;       // 电流初始值
//    lkmtech->electric->TorqueCurrent = 0; // 转矩电流初始值
//    
//    // 初始化编码器参数
//    lkmtech->encoder->Encoder = 0;        // 编码器值
//    lkmtech->encoder->EncoderRaw = 0;     // 原始编码器值
//    lkmtech->encoder->EncoderOffset = 0;  // 编码器偏移量
//    lkmtech->encoder->Velocity = 0;       // 速度值
//    lkmtech->encoder->CircleAngle = 0;    // 单圈角度
//    lkmtech->encoder->MultiAngle = 0;     // 多圈角度
//		
//		lkmtech->limit->accellimit	=	0;
//		lkmtech->limit->speedlimit = 0;
//		lkmtech->limit->torquelimit = 0;
//    
//    // 设置当前接收类型为无效值
//    *lkmtech->current_recv_type = recv_type_count + 1;
//    
//    return lkmtech;
//}

///**
// * @brief 读取电机状态1信息
// * @param recv_type 接收数据类型指针，用于标识返回数据的类型
// * @note 发送0x9A指令获取温度、电压、电流等基本信息
// */
//void Lkmtech_Read_Motor_State1(Recv_Type *recv_type)
//{
//    *recv_type = recv_state1;  // 设置接收数据类型为状态1
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x9A;           // 状态1读取指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 清除电机错误状态
// * @note 发送0x9B指令清除电机的错误标志
// */
//void Lkmtech_Clear_Motor_Error(void)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x9B;           // 清除错误指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取电机状态2信息
// * @param recv_type 接收数据类型指针
// * @note 发送0x9C指令获取温度、转矩电流、速度、编码器等详细信息
// */
//void Lkmtech_Read_Motor_State2(Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x9C;           // 状态2读取指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 关闭电机
// * @note 发送0x80指令使电机进入关闭状态
// */
//void Lkmtech_Close_Motor(void)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x80;           // 关闭电机指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 开启电机
// * @note 发送0x88指令使电机进入工作状态
// */
//void Lkmtech_Open_Motor(void)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x88;           // 开启电机指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 停止电机
// * @note 发送0x81指令立即停止电机运转
// */
//void Lkmtech_Stop_Motor(void)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x81;           // 停止电机指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 刹车控制
// * @param state 刹车状态：打开、关闭或读取状态
// * @param recv_type 接收数据类型指针
// * @note 发送0x8C指令控制刹车或读取刹车状态
// */
//void Lkmtech_Break_Control(Break_State_t state, Recv_Type *recv_type)
//{
//    *recv_type = recv_break;   // 设置接收数据类型为刹车状态
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x8C;           // 刹车控制指令
//    
//    // 根据刹车状态设置参数
//    if(state == Break_Open)
//    {
//        txbuf[1] = 0x00;       // 打开刹车
//    }
//    else if(state == Break_Close)
//    {
//        txbuf[1] = 0x01;       // 关闭刹车
//    }
//    else if(state == Read_Break_State)
//    {
//        txbuf[1] = 0x10;       // 读取刹车状态
//    }
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 开环控制
// * @param txdata 控制数据数组[2字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA0指令进行电机开环控制
// */
//void Lkmtech_Open_Loop_Control(int8_t txdata[2], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA0;           // 开环控制指令
//    txbuf[4] = (uint8_t)txdata[0];  // 控制数据字节1
//    txbuf[5] = (uint8_t)txdata[1];  // 控制数据字节2
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 转矩环控制
// * @param txdata 转矩控制数据数组[2字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA1指令进行电机转矩环控制
// */
//void Lkmtech_Torque_Loop_Control(int8_t txdata[2], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA1;           // 转矩环控制指令
//    txbuf[4] = (uint8_t)txdata[0];  // 转矩数据字节1
//    txbuf[5] = (uint8_t)txdata[1];  // 转矩数据字节2
//    SendLkmtechInstruction(txbuf);
//}

//HAL_StatusTypeDef state;
///**
// * @brief 速度环控制模式1
// * @param txdata 速度控制数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA2指令进行电机速度环控制
// */
//void Lkmtech_Speed_Loop_Control1(int8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA2;           // 速度环控制指令1
//    txbuf[4] = (uint8_t)txdata[0];  // 速度数据字节1
//    txbuf[5] = (uint8_t)txdata[1];  // 速度数据字节2
//    txbuf[6] = (uint8_t)txdata[2];  // 速度数据字节3
//    txbuf[7] = (uint8_t)txdata[3];  // 速度数据字节4
//    state = SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 速度环控制模式2
// * @param txdata 速度控制数据数组[6字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xAD指令进行电机速度环控制（扩展模式）
// */
//void Lkmtech_Speed_Loop_Control2(int8_t txdata[6], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xAD;           // 速度环控制指令2
//    txbuf[2] = txdata[0];      // 速度数据字节1
//    txbuf[3] = txdata[1];      // 速度数据字节2
//    txbuf[4] = txdata[2];      // 速度数据字节3
//    txbuf[5] = txdata[3];      // 速度数据字节4
//    txbuf[6] = txdata[4];      // 速度数据字节5
//    txbuf[7] = txdata[5];      // 速度数据字节6
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 多圈位置闭环控制模式1
// * @param txdata 位置控制数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA3指令进行电机多圈位置闭环控制
// */
//void Lkmtech_Multi_Position_Closed_Loop1(int8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA3;           // 多圈位置闭环指令1
//    txbuf[4] = txdata[0];      // 位置数据字节1
//    txbuf[5] = txdata[1];      // 位置数据字节2
//    txbuf[6] = txdata[2];      // 位置数据字节3
//    txbuf[7] = txdata[3];      // 位置数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 多圈位置闭环控制模式2
// * @param MaxSpeed 最大速度限制[2字节]
// * @param txdata 位置控制数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA4指令进行带速度限制的多圈位置闭环控制
// */
//void Lkmtech_Multi_Position_Closed_Loop2(uint8_t MaxSpeed[2], int16_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA4;           // 多圈位置闭环指令2
//    txbuf[2] = MaxSpeed[0];    // 最大速度字节1
//    txbuf[3] = MaxSpeed[1];    // 最大速度字节2
//    txbuf[4] = txdata[0];      // 位置数据字节1
//    txbuf[5] = txdata[1];      // 位置数据字节2
//    txbuf[6] = txdata[2];      // 位置数据字节3
//    txbuf[7] = txdata[3];      // 位置数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 单圈位置闭环控制模式1
// * @param Dirction 转动方向
// * @param txdata 位置控制数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA5指令进行电机单圈位置闭环控制
// */
//void Lkmtech_Single_Position_Closed_Loop1(bool Dirction, uint8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA5;           // 单圈位置闭环指令1
//    txbuf[1] = Dirction;       // 转动方向
//    txbuf[4] = txdata[0];      // 位置数据字节1
//    txbuf[5] = txdata[1];      // 位置数据字节2
//    txbuf[6] = txdata[2];      // 位置数据字节3
//    txbuf[7] = txdata[3];      // 位置数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 单圈位置闭环控制模式2
// * @param Dirction 转动方向
// * @param MaxSpeed 最大速度限制[2字节]
// * @param txdata 位置控制数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA6指令进行带速度限制的单圈位置闭环控制
// */
//void Lkmtech_Single_Position_Closed_Loop2(bool Dirction, uint8_t MaxSpeed[2], uint8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA6;           // 单圈位置闭环指令2
//    txbuf[1] = Dirction;       // 转动方向
//    txbuf[2] = MaxSpeed[0];    // 最大速度字节1
//    txbuf[3] = MaxSpeed[1];    // 最大速度字节2
//    txbuf[4] = txdata[0];      // 位置数据字节1
//    txbuf[5] = txdata[1];      // 位置数据字节2
//    txbuf[6] = txdata[2];      // 位置数据字节3
//    txbuf[7] = txdata[3];      // 位置数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 角度增量闭环控制模式1
// * @param txdata 角度增量数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA7指令进行电机角度增量闭环控制
// */
//void Lkmtech_AngleCrement_Closed_Loop1(int8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA7;           // 角度增量闭环指令1
//    txbuf[4] = txdata[0];      // 角度增量数据字节1
//    txbuf[5] = txdata[1];      // 角度增量数据字节2
//    txbuf[6] = txdata[2];      // 角度增量数据字节3
//    txbuf[7] = txdata[3];      // 角度增量数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 角度增量闭环控制模式2
// * @param MaxSpeed 最大速度限制[2字节]
// * @param txdata 角度增量数据数组[4字节]
// * @param recv_type 接收数据类型指针
// * @note 发送0xA8指令进行带速度限制的角度增量闭环控制
// */
//void Lkmtech_AngleCrement_Closed_Loop2(uint8_t MaxSpeed[2], int8_t txdata[4], Recv_Type *recv_type)
//{
//    *recv_type = recv_state2;  // 设置接收数据类型为状态2
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xA8;           // 角度增量闭环指令2
//    txbuf[2] = MaxSpeed[0];    // 最大速度字节1
//    txbuf[3] = MaxSpeed[1];    // 最大速度字节2
//    txbuf[4] = txdata[0];      // 角度增量数据字节1
//    txbuf[5] = txdata[1];      // 角度增量数据字节2
//    txbuf[6] = txdata[2];      // 角度增量数据字节3
//    txbuf[7] = txdata[3];      // 角度增量数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取控制参数
// * @param Control_Paramenter_Index 控制参数索引
// * @note 发送0xB0指令读取指定的电机控制参数
// */
//void Lkmtech_Read_Control_Para(uint8_t Control_Paramenter_Index)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xB0;                     // 读取控制参数指令
//    txbuf[1] = Control_Paramenter_Index; // 参数索引
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取控制参数
// * @param Control_Paramenter_Index 控制参数索引
// * @note 发送0xB0指令读取指定的电机控制参数
// */
//void Lkmtech_Read_TorqueLimit(Recv_Type *recv_type)
//{
//		*recv_type = recv_torquelimit;
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xB0;                     // 读取控制参数指令
//    txbuf[1] = 0x10; // 参数索引
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取控制参数
// * @param Control_Paramenter_Index 控制参数索引
// * @note 发送0xB0指令读取指定的电机控制参数
// */
//void Lkmtech_Read_AccelLimit(Recv_Type *recv_type)
//{
//		*recv_type = recv_accellimit;
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xB0;                     // 读取控制参数指令
//    txbuf[1] = 0x12; // 参数索引
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取控制参数
// * @param Control_Paramenter_Index 控制参数索引
// * @note 发送0xB0指令读取指定的电机控制参数
// */
//void Lkmtech_Read_SpeedLimit(Recv_Type *recv_type)
//{
//		*recv_type = recv_speedlimit;
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0xB0;                     // 读取控制参数指令
//    txbuf[1] = 0x14; // 参数索引
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取编码器信息
// * @param recv_type 接收数据类型指针
// * @note 发送0x90指令读取编码器值、原始值和速度
// */
//void Lkmtech_Read_Encoder(Recv_Type *recv_type)
//{
//    *recv_type = recv_encoder; // 设置接收数据类型为编码器信息
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x90;           // 读取编码器指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 写入编码器偏移量
// * @param EncoderOffset 编码器偏移量数据[2字节]
// * @note 发送0x91指令设置编码器偏移量
// */
//void Lkmtech_Write_EncoderOffset(uint8_t EncoderOffset[2])
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x91;           // 写入编码器偏移指令
//    txbuf[6] = EncoderOffset[0]; // 偏移量字节1
//    txbuf[7] = EncoderOffset[1]; // 偏移量字节2
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 设置当前位置为零点
// * @note 发送0x19指令将电机当前位置设置为编码器零点
// */
//void Lkmtech_Write_Current_Position_As_ZeroPoint(void)
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x19;           // 设置零点指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取单圈角度
// * @param recv_type 接收数据类型指针
// * @note 发送0x94指令读取电机单圈角度值
// */
//void Lkmtech_Read_Circle_Angle(Recv_Type *recv_type)
//{
//    *recv_type = recv_circle_angle; // 设置接收数据类型为单圈角度
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x94;           // 读取单圈角度指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 读取多圈角度
// * @param recv_type 接收数据类型指针
// * @note 发送0x92指令读取电机多圈角度值
// */
//void Lkmtech_Read_Multi_Angle(Recv_Type *recv_type)
//{
//    *recv_type = recv_multi_angle; // 设置接收数据类型为多圈角度
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x92;           // 读取多圈角度指令
//    SendLkmtechInstruction(txbuf);
//}

///**
// * @brief 设置多圈角度为当前位置
// * @param MotorAngle 电机角度数据[4字节]
// * @note 发送0x95指令设置电机的多圈角度值
// */
//void Lkmtech_Set_Multi_Angle_To_Current_Position(int8_t MotorAngle[4])
//{
//    uint8_t txbuf[8] = {0};
//    txbuf[0] = 0x95;           // 设置多圈角度指令
//    txbuf[4] = MotorAngle[0];  // 角度数据字节1
//    txbuf[5] = MotorAngle[1];  // 角度数据字节2
//    txbuf[6] = MotorAngle[2];  // 角度数据字节3
//    txbuf[7] = MotorAngle[3];  // 角度数据字节4
//    SendLkmtechInstruction(txbuf);
//}

///****************************** 数据接收处理函数 ******************************/

/**
 * @brief 处理电机状态1数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析状态1数据：温度、电压、电流、电机状态
 */
void Lkmtech_Recv_Motor_State1(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->state->Temperature = (int8_t)Can_Rx_Buf[1];  // 温度值
    lkmtech->electric->Voltage  = (int16_t)(Can_Rx_Buf[3] << 8 | Can_Rx_Buf[2]);  // 电压值
    lkmtech->electric->Current  = (int16_t)(Can_Rx_Buf[5] << 8 | Can_Rx_Buf[4]);  // 电流值
    lkmtech->state->MotorState  = Can_Rx_Buf[6];          // 电机状态
    lkmtech->state->ErrorState  = Can_Rx_Buf[7];          // 错误状态
}

/**
 * @brief 处理电机状态2数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析状态2数据：温度、转矩电流、速度、编码器值
 */
void Lkmtech_Recv_Motor_State2(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->state->Temperature     = (int8_t)Can_Rx_Buf[1];  // 温度值
    lkmtech->electric->TorqueCurrent = (int16_t)(Can_Rx_Buf[3] << 8 | Can_Rx_Buf[2]);  // 转矩电流
    lkmtech->encoder->Velocity      = (int16_t)(Can_Rx_Buf[5] << 8 | Can_Rx_Buf[4]);  // 速度值
    lkmtech->encoder->Encoder       = (uint16_t)(Can_Rx_Buf[7] << 8 | Can_Rx_Buf[6]);  // 编码器值
}

/**
 * @brief 处理刹车状态数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析刹车状态数据
 */
void Lkmtech_Recv_Break_State(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->state->BreakState = Can_Rx_Buf[1];  // 刹车状态
}

/**
 * @brief 处理编码器数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析编码器数据：编码器值、原始值、速度
 */
void Lkmtech_Recv_Encoder(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->encoder->Encoder = (uint16_t)(Can_Rx_Buf[3] << 8 | Can_Rx_Buf[2]);    // 编码器值
    lkmtech->encoder->EncoderRaw = (uint16_t)(Can_Rx_Buf[5] << 8 | Can_Rx_Buf[4]); // 原始编码器值
    lkmtech->encoder->Velocity = (int16_t)(Can_Rx_Buf[7] << 8 | Can_Rx_Buf[6]);    // 速度值
}

/**
 * @brief 处理单圈角度数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析单圈角度数据（32位）
 */
void Lkmtech_Recv_Circle_Angle(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->encoder->CircleAngle = (uint32_t)(Can_Rx_Buf[7] << 24 | 
                                               Can_Rx_Buf[6] << 16 | 
                                               Can_Rx_Buf[5] <<  8 | 
                                               Can_Rx_Buf[4]);  // 单圈角度值
}

/**
 * @brief 处理多圈角度数据
 * @param Can_Rx_Buf CAN接收数据缓冲区
 * @param lkmtech 电机控制句柄指针
 * @note 解析多圈角度数据（64位）
 */
void Lkmtech_Recv_Multi_Angle(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
    lkmtech->encoder->MultiAngle = (int64_t)((uint64_t)Can_Rx_Buf[7] << 48 |
                                             (uint64_t)Can_Rx_Buf[6] << 40 | 
                                             (uint64_t)Can_Rx_Buf[5] << 32 | 
                                             (uint64_t)Can_Rx_Buf[4] << 24 | 
                                             (uint64_t)Can_Rx_Buf[3] << 16 | 
                                             (uint64_t)Can_Rx_Buf[2] <<  8 | 
                                             (uint64_t)Can_Rx_Buf[1]);  // 多圈角度值
}

void Lkmtech_Recv_TorqueLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
		lkmtech->limit->torquelimit = (int16_t)(Can_Rx_Buf[5] << 8 | Can_Rx_Buf[4]);
	
}

void Lkmtech_Recv_AccelLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
		lkmtech->limit->accellimit = (int32_t)(Can_Rx_Buf[7] << 24| 
																					Can_Rx_Buf[6] << 16|
																					Can_Rx_Buf[5] << 8 | 
																					Can_Rx_Buf[4]);
	
}

void Lkmtech_Recv_SpeedLimit(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech)
{
		lkmtech->limit->speedlimit = (int32_t)(Can_Rx_Buf[7] << 24| 
																					Can_Rx_Buf[6] << 16|
																					Can_Rx_Buf[5] << 8 | 
																					Can_Rx_Buf[4]);
}