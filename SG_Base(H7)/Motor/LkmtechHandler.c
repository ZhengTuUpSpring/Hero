/**
 * @file: LkmtechHandler.c
 * @author: linruiyuan
 * @date: 2025-10-23
 * @version: 1.0
 * @description: Lkmtech电机数据处理模块
 *               负责电机数据的接收、解析和分发处理
 */

#include "LkmtechHandler.h"

/**
 * @brief 电机数据解析函数指针类型定义
 * @description 用于定义统一的CAN数据解析函数接口
 */
typedef void (*Lkmtech_Resolver_Func)(uint8_t Can_Rx_Buf[8], Lkmtech_Handle_t *lkmtech);

/**
 * @brief YAW轴电机控制句柄
 * @description 全局YAW轴电机实例，用于控制YAW方向的电机
 * @note 可根据需要扩展为其他轴的电机控制
 */
//Lkmtech_Handle_t *YawAxis_Lkmtech = NULL;

/**
 * @brief Lkmtech模块初始化函数
 * @description 初始化偏航轴电机控制句柄，分配相关资源
 * @note 应在系统启动时调用一次，初始化电机控制环境
 * @usage 
 *   - 在系统初始化阶段调用
 *   - 为电机控制分配内存和初始化参数
 * @example
 *   Lkmtech_Init(); // 系统初始化时调用
 */
void Lkmtech_Init(void)
{
    /* 初始化偏航轴电机控制句柄 */
//    YawAxis_Lkmtech = Lkmtech_Handle_Init();
    
    /* 可在此添加其他初始化代码，如：
     * - 电机参数配置
     * - 编码器校准
     * - 错误状态清零
     */
}

/**
 * @brief CAN接收数据分发处理函数
 * @description 根据当前接收数据类型，调用相应的数据解析函数
 *              使用函数指针数组实现高效的数据路由
 * @param Can_Rx_Buf CAN接收数据缓冲区，8字节数据
 * @param lkmtech 电机控制句柄指针，用于存储解析后的数据
 * @note 
 *   - 通过current_recv_type确定当前数据类型
 *   - 使用函数指针数组避免复杂的switch-case结构
 *   - 自动过滤无效的数据类型
 * @warning 
 *   - 确保current_recv_type在调用前已正确设置
 *   - CAN_Rx_Buf必须包含8字节有效数据
 * @usage
 *   - 在CAN接收中断中调用
 *   - 根据指令类型设置current_recv_type后调用此函数
 * @example
 *   // 在CAN接收回调函数中
 *   current_recv_type = recv_state1;
 *   Lkmtech_Recv_Data(rx_data, motor_handle);
 */
void Lkmtech_Recv_Data( Lkmtech_Handle_t *lkmtech,uint8_t Can_Rx_Buf[8])
{
    /* 
     * 函数指针数组：将接收数据类型映射到对应的解析函数
     * 数组索引与Recv_Type枚举值一一对应
     */
    Lkmtech_Resolver_Func func[recv_type_count] = {
        Lkmtech_Recv_Motor_State1,      // recv_state1 -> 状态1解析函数
        Lkmtech_Recv_Motor_State2,      // recv_state2 -> 状态2解析函数  
        Lkmtech_Recv_Break_State,       // recv_break -> 刹车状态解析函数
        Lkmtech_Recv_Encoder,           // recv_encoder -> 编码器解析函数
        Lkmtech_Recv_Circle_Angle,      // recv_circle_angle -> 单圈角度解析函数
        Lkmtech_Recv_Multi_Angle,       // recv_multi_angle -> 多圈角度解析函数
				Lkmtech_Recv_TorqueLimit,
				Lkmtech_Recv_AccelLimit,
				Lkmtech_Recv_SpeedLimit
    };
    
    /* 
     * 数据有效性检查和处理
     * 条件：
     * 1. current_recv_type >= 0：确保不是负值
     * 2. current_recv_type != 7：排除初始化时的无效值(recv_type_count+1)
     * 3. 隐含条件：current_recv_type < recv_type_count (通过数组访问保证)
     */
    if(*(lkmtech->current_recv_type) >= 0 && *(lkmtech->current_recv_type) != recv_type_count +1)
    {
        /* 
         * 根据当前接收类型调用对应的解析函数
         * 使用函数指针数组实现高效的分发机制
         */
        func[*(lkmtech->current_recv_type)](Can_Rx_Buf, lkmtech);
        
				Lkmtech_Reset_Receive_State(lkmtech);
        /* 
         * 处理完成后可在此添加：
         * - 数据校验
         * - 状态更新
         * - 事件触发
         * - 错误处理
         */
    }
    else
    {
        /* 
         * 无效数据类型的处理
         * 可在此添加：
         * - 错误计数
         * - 日志记录
         * - 调试输出
         */
        // printf("Warning: Invalid receive type: %d\n", *(lkmtech->current_recv_type));
    }
}

/****************************** 可能的扩展函数 ******************************/

/**
 * @brief 检查电机是否就绪
 * @param lkmtech 电机控制句柄
 * @return bool true-就绪，false-未就绪
 * @description 检查电机初始化状态和基本通信
 */
bool Lkmtech_Is_Ready(Lkmtech_Handle_t *lkmtech)
{
    return (lkmtech != NULL) && 
           (lkmtech->state != NULL) && 
           (lkmtech->electric != NULL) && 
           (lkmtech->encoder != NULL);
}

/**
 * @brief 重置电机接收状态
 * @param lkmtech 电机控制句柄
 * @description 将当前接收类型重置为初始状态
 */
void Lkmtech_Reset_Receive_State(Lkmtech_Handle_t *lkmtech)
{
    if(lkmtech != NULL && lkmtech->current_recv_type != NULL)
    {
        *(lkmtech->current_recv_type) = recv_type_count + 1; // 设置为无效值
    }
}