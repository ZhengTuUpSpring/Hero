#ifndef POWER_MODEL_RLS_H
#define POWER_MODEL_RLS_H

#include "stdint.h"
#include "arm_math.h"

// 定义功率模型结构体（使用ARM矩阵结构）
typedef struct {
    // ========== 已知物理参数 ==========
    float k0;       // 转矩常数 (τ = k0 * I)
    float k3;       // 固定损耗
    float lambda;   // 遗忘因子
    
    // ========== 待估计的动态参数 ==========
    float k1;       // 摩擦损耗系数
    float k2;       // 铜损系数
    
    // ========== RLS算法内部状态 ==========
    arm_matrix_instance_f32 theta_mat;  // 参数向量 (3x1)
    arm_matrix_instance_f32 P_mat;      // 协方差矩阵 (3x3)
    arm_matrix_instance_f32 K_mat;      // 增益向量 (3x1)
    arm_matrix_instance_f32 phi_mat;    // 回归向量 (3x1)
    
    // 数据存储数组
    float theta_data[3];    // θ向量数据
    float P_data[9];        // P矩阵数据（行优先存储）
    float K_data[3];        // K向量数据
    float phi_data[3];      // φ向量数据
    
    uint32_t update_count;
    float last_torque;
    float last_speed;
} PowerModelRLS;

// 函数声明
void PowerModelRLS_init(PowerModelRLS* model, float k0, float k3_init, float lambda);
void PowerModelRLS_update(PowerModelRLS* model, float current, float speed_rpm, 
                         float power_measured, float dt);
void PowerModelRLS_update_batch(PowerModelRLS models[], int count,
                               float currents[], float speeds_rpm[],
                               float powers[], float dt);
float PowerModelRLS_get_k1(PowerModelRLS* model);
float PowerModelRLS_get_k2(PowerModelRLS* model);
void PowerModelRLS_reset(PowerModelRLS* model);

#endif