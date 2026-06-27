/**
 * @file: Power_Control.h
 * @author: linruiyuan
 * @date: 2026-1-21
 * @version: 1.0
 * @description: 底盘功率控制模块头文件
 *               定义功率控制相关的常量、数据结构和函数接口
 */

#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "stdio.h"
#include "M3508Handler.h"
#include "FDCANHandler.h"

/**
 * @defgroup 功率模型参数组
 * @brief 功率计算模型的关键参数定义
 * @{
 */

#define Static_Power 1.254f        /**< 静态功率消耗（W） */

/* 已注释的平方速度模型参数 */
//#define Yaw_K1 96.1570f          /**< 偏航轴转矩平方系数（旧模型） */
//#define Yaw_K2 0.0f              /**< 偏航轴速度系数（旧模型） */
//#define Yaw_K3 0.5267f           /**< 偏航轴转矩速度交叉项系数（旧模型） */

//#define Wheel_K1 330.5747        /**< 轮毂转矩平方系数（旧模型） */
//#define Wheel_K2 2.5e-05f        /**< 轮毂速度系数（旧模型） */
//#define Wheel_K3 0.7802f         /**< 轮毂转矩速度交叉项系数（旧模型） */

/* 当前使用的绝对值速度模型参数 */
#define Yaw_K1 96.3776f            /**< 偏航轴转矩平方系数 */
#define Yaw_K2 0.0034f             /**< 偏航轴绝对速度系数 */
#define Yaw_K3 0.4658f             /**< 偏航轴转矩速度交叉项系数 */

#define Wheel_K1 321.4827f         /**< 轮毂转矩平方系数 */
#define Wheel_K2 0.0077f           /**< 轮毂绝对速度系数 */
#define Wheel_K3 0.8817f           /**< 轮毂转矩速度交叉项系数 */         /**< 轮毂转矩速度交叉项系数 */

/**
 * @defgroup 转矩转换系数组
 * @brief 电流到转矩的转换系数
 * @{
 */
#define Yaw_Kr   0.0375f           /**< 偏航轴电流-转矩转换系数（N·m/A） */
#define Wheel_Kr 0.0201581027670374f /**< 轮毂电流-转矩转换系数（N·m/A） */
/** @} */

/**
 * @defgroup 最终转矩系数组
 * @brief 考虑CAN数据缩放后的转矩系数
 * @{
 */
#define Yaw_T_Coeff   Yaw_Kr   * (20.0f/16384.0f)    /**< 偏航轴最终转矩系数 */
#define Wheel_T_Coeff Wheel_Kr * (20.0f/16384.0f)    /**< 轮毂最终转矩系数 */
/** @} */

#define Velocity_Constant 0.1047120418848168f /**< 速度转换常数（RPM到rad/s） */

#define Max_Power 90.0f           /**< 底盘最大允许功率（W） */
/** @} */

typedef enum
{
	UNINIT = 0,
	POWER_METER  = 1,
	POWER_CONTROL = 2
}SupCap_State_Handle_t;

/**
 * @brief 功率数据结构
 * @description 存储轮毂和偏航电机的功率值
 * @usage 用于功率计算和分配
 * @example
 *   Power_t power;
 *   power.wheel_power = 10.5f;
 *   power.yaw_power = 5.2f;
 */
typedef struct
{
	float wheel_power;            /**< 轮毂电机功率（W） */
	float yaw_power;              /**< 偏航电机功率（W） */
}Power_t;

/**
 * @brief 功率模块数据结构
 * @description 封装单个电机轴（轮毂或偏航）的功率计算功能
 * @note 使用函数指针实现策略模式，便于模块化扩展
 * @usage 作为Chassis_Power_Modul_t的子结构
 */
typedef struct
{
		float pre_chassis_power;                /**< 上一周期底盘功率（W） */
		float (*get_rpm_feedback)(Steering_Handle_t *steer);      /**< 获取当前转速函数指针 */
	  float (*get_tor_feedback)(Steering_Handle_t *steer);      /**< 获取当前转矩函数指针 */
		float (*get_tor_forecast)(Forecast_Steer_t *fore);       /**< 获取预测转矩函数指针 */
		float (*get_a)();                                        /**< 获取二次方程系数A函数指针 */
	  float (*get_b)(Steering_Handle_t *steer);                  /**< 获取二次方程系数B函数指针 */
	  float (*get_c)(Steering_Handle_t *steer,Power_t *power);   /**< 获取二次方程系数C函数指针 */
	  float (*get_delta)(Steering_Handle_t *steer,Power_t *power); /**< 获取判别式Δ函数指针 */
}Power_Modul_t;

/**
 * @brief 底盘功率模块主数据结构
 * @description 管理整个底盘功率控制系统
 * @usage 作为功率控制模块的主控制结构
 * @example
 *   Chassis_Power_Modul_t modul;
 *   Chassis_Power_Modul_Init(&modul);
 */
typedef struct 
{
		SupCap_State_Handle_t sup_state;
		float act_chassis_power;          /**< 实际底盘总功率（W） */
		float supercap_power;             /**< 超级电容输出功率（W） */
		Power_Modul_t yaw;                /**< 偏航轴功率 */
		Power_Modul_t wheel;              /**< 轮毂功率 */
		bool (*float_equal)(float a,float b); /**< 浮点数近似相等判断函数指针 */
}Chassis_Power_Modul_t;

/**
 * @brief 底盘功率模块初始化函数
 * @description 初始化底盘功率控制模块的所有参数和函数指针
 * @param[inout] modul 底盘功率模块数据结构指针
 * @note 必须在系统启动时调用一次
 * @usage 
 *   - 系统初始化阶段调用
 *   - 初始化所有函数指针和参数
 * @example
 *   Chassis_Power_Modul_t modul;
 *   Chassis_Power_Modul_Init(&modul);
 */
void Chassis_Power_Modul_Init(Chassis_Power_Modul_t *modul);

bool SuperCap_Modify(Chassis_Power_Modul_t *modul,SupCap_State_Handle_t state);

/**
 * @brief 预测功率计算函数
 * @description 根据当前状态和预测转矩计算未来功率需求
 * @param[in] modul 底盘功率模块数据结构指针
 * @param[in] steer 转向模块控制句柄指针
 * @param[in] fs 预测转向数据结构指针
 * @return Power_t 计算得到的预测功率
 * @note 使用二次功率模型计算预测功率
 * @usage 在功率控制循环中计算功率需求
 * @example
 *   Power_t forecast = Forecast_Power_Cal(&modul, &steer, &fs);
 */
Power_t Forecast_Power_Cal(Chassis_Power_Modul_t *modul,Steering_Handle_t *steer,Forecast_Steer_t *fs);

/**
 * @brief 功率控制主函数
 * @description 根据功率限制调整预测转矩，确保总功率不超限
 * @param[inout] modul 底盘功率模块数据结构指针
 * @param[in] steer 转向模块控制句柄指针数组（4个轮子）
 * @param[inout] fs 预测转向数据结构数组（将被调整）
 * @param[in] power 原始功率数据数组
 * @return bool 功率控制是否成功执行
 * @note 
 *   - 根据功率分配策略（Power_Factor）调整转矩
 *   - 使用二次方程求解最优转矩值
 *   - 处理判别式异常情况
 * @usage 在主控制循环中调用以限制功率
 * @example
 *   bool success = Power_Control(&modul, steer_array, fs_array, power_array);
 */
bool Power_Control(Chassis_Power_Modul_t *modul,Steering_Handle_t *steer,Forecast_Steer_t *fs,Power_t *power);


bool Recv_SuperCap_Data(Chassis_Power_Modul_t *modul,uint8_t *buf);
#endif /* POWER_CONTROL_H */