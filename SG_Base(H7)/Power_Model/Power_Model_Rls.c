#include "Power_Model_Rls.h"

#include <string.h>
#include <math.h>

//PowerModelRLS ChassisPower[8];

void PowerModelRLS_init(PowerModelRLS* model, 
                       float k0, float k3, 
                       float lambda) {
    
    if (!model) return;
    
    // ========== ����1�������������� ==========
    model->k0 = k0;
    model->k3 = k3;
    model->lambda = lambda;
    
    // ========== ����2����ʼ���������� ==========
    model->k1 = 0.1f;
    model->k2 = 1.0f;
    
    // ========== ����3����ʼ��ARM�����? ==========
    // ��ʼ���������� �� (3x1)
    model->theta_data[0] = 1.0f;      // �Ӧ�ϵ���̶�Ϊ1
    model->theta_data[1] = model->k1; // k1��ʼֵ
    model->theta_data[2] = model->k2; // k2��ʼֵ
    arm_mat_init_f32(&model->theta_mat, 3, 1, model->theta_data);

    // ��ʼ���ع����� �� (3x1)
    arm_mat_init_f32(&model->phi_mat, 3, 1, model->phi_data);

    // ��ʼ���������� K (3x1)
    arm_mat_init_f32(&model->K_mat, 3, 1, model->K_data);
    
    // ��ʼ��Э�������? P (3x3)
    // ��������P��������
    memset(model->P_data, 0, sizeof(model->P_data));
    // ���öԽ���Ϊ1000���߲�ȷ���ԣ�
    for (int i = 0; i < 3; i++) {
        model->P_data[i * 3 + i] = 1000.0f;  // �����ȴ洢
    }
    arm_mat_init_f32(&model->P_mat, 3, 3, model->P_data);
    
    // ========== ����4�����ü����� ==========
    model->update_count = 0;
    model->last_torque = 0.0f;
    model->last_speed = 0.0f;
}
	 
void PowerModelRLS_update(PowerModelRLS* model,
                         float current,
                         float speed_rpm,
                         float power_measured,
                         float dt) {
    
    if (!model || dt <= 0.0f) return;
    
    // ========== ����1������Ԥ���� ==========
    float speed_rad, torque, speed_abs, torque_sq;
    float32_t temp;
    
    // ʹ��ARM��ת��ת��
    arm_scale_f32(&speed_rpm, 0.10471975511965977f, &speed_rad, 1);
    
    // ����ת��
    torque = model->k0 * current;
    
    // ����ת�پ���ֵ - ARM�Ż�
    arm_abs_f32(&speed_rad, &speed_abs, 1);
    
    // ����ת��ƽ�� - ARM�Ż�
    arm_mult_f32(&torque, &torque, &torque_sq, 1);
    
    // ========== ����2�������ع����� �� ==========
    float temp_array[3];
    
    // ���� �Ӧ� - ARM�Ż�
    arm_mult_f32(&torque, &speed_rad, &temp_array[0], 1);
    
    // |��| �Ѽ���
    temp_array[1] = speed_abs;
    
    // ��2 �Ѽ���
    temp_array[2] = torque_sq;
    
    // �����ݸ��Ƶ�phi����
    memcpy(model->phi_data, temp_array, sizeof(temp_array));
    
    // ========== ����3��׼���۲�ֵ y ==========
    float y = power_measured - model->k3;
    
    // ========== ����4��RLS���ĵ��� ==========
    // 4.1 ���� P * �� �� ��? * P * ��
    float P_phi_data[3];
    arm_matrix_instance_f32 P_phi_mat;
    arm_mat_init_f32(&P_phi_mat, 3, 1, P_phi_data);
    
    // ARM�Ż�����˷�?
    arm_mat_mult_f32(&model->P_mat, &model->phi_mat, &P_phi_mat);
    
    // ���� ��? * P * �� - ARM���?
    arm_dot_prod_f32(model->phi_data, P_phi_data, 3, &temp);
    float phi_T_P_phi = temp;
    
    // 4.2 ������������ K = P * �� / (�� + ��? * P * ��)
    float denominator = model->lambda + phi_T_P_phi;
    
    // ��ֹ������ - ʹ��ARM����ֵ���?
    float abs_denominator;
    arm_abs_f32(&denominator, &abs_denominator, 1);
    if (abs_denominator < 1e-6f) {
        denominator = 1e-6f;
    }
    
    // ��������K - ARM�Ż�����
    float inv_denominator = 1.0f / denominator;
    arm_scale_f32(P_phi_data, inv_denominator, model->K_data, 3);
    
    // 4.3 ���������� e = y - ��? * ��
    arm_dot_prod_f32(model->phi_data, model->theta_data, 3, &temp);
    float phi_T_theta = temp;
    float error = y - phi_T_theta;
    
    // 4.4 ���²������� �� = �� + K * e
    float K_e_data[3];
    arm_scale_f32(model->K_data, error, K_e_data, 3);
    arm_add_f32(model->theta_data, K_e_data, model->theta_data, 3);
    
    // 4.5 ����Э�������? P = (P - K * ��? * P) / ��
    float K_phiT_data[9];
    arm_matrix_instance_f32 K_phiT_mat;
    arm_mat_init_f32(&K_phiT_mat, 3, 3, K_phiT_data);
    
    // �������?: K * ��?
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            K_phiT_data[i * 3 + j] = model->K_data[i] * model->phi_data[j];
        }
    }
    
    // ���� K * ��? * P - ARM����˷�?
    float K_phiT_P_data[9];
    arm_matrix_instance_f32 K_phiT_P_mat;
    arm_mat_init_f32(&K_phiT_P_mat, 3, 3, K_phiT_P_data);
    arm_mat_mult_f32(&K_phiT_mat, &model->P_mat, &K_phiT_P_mat);
    
    // ���� P - K*��?*P - ARM�������?
    float P_minus_data[9];
    arm_matrix_instance_f32 P_minus_mat;
    arm_mat_init_f32(&P_minus_mat, 3, 3, P_minus_data);
    arm_mat_sub_f32(&model->P_mat, &K_phiT_P_mat, &P_minus_mat);
    
    // ���ո���: P = (P - K*��?*P) / �� - ARM��������
    float inv_lambda = 1.0f / model->lambda;
    arm_mat_scale_f32(&P_minus_mat, inv_lambda, &model->P_mat);
    
    // ========== ����5��������һ�� ==========
    float abs_theta0;
    arm_abs_f32(&model->theta_data[0], &abs_theta0, 1);
    
    if (abs_theta0 > 0.01f) {
        float scale;
        // ��ȡ��[0]�ĵ���
        scale = 1.0f / model->theta_data[0];
        
        // ��һ��k1��k2 - ARM�Ż�
        arm_scale_f32(&model->theta_data[1], scale, &model->k1, 1);
        arm_scale_f32(&model->theta_data[2], scale, &model->k2, 1);
        
        // ���æ�����
        model->theta_data[0] = 1.0f;
        model->theta_data[1] = model->k1;
        model->theta_data[2] = model->k2;
    }
    
    // ========== ����6������Ӧ���¹̶����k3 ==========
    float abs_torque, abs_speed;
    arm_abs_f32(&torque, &abs_torque, 1);
    arm_abs_f32(&speed_rad, &abs_speed, 1);
    
    if (abs_torque < 0.1f && abs_speed < 1.0f) {
        float alpha = 0.01f;
        // һ�׵�ͨ�˲�
        model->k3 = (1.0f - alpha) * model->k3 + alpha * power_measured;
    }
    
    // ========== ����7������״̬ ==========
    model->last_torque = torque;
    model->last_speed = speed_rad;
    model->update_count++;
    
    // ========== ����8������ά��Э�������? ==========
    if (model->update_count % 100 == 0) {
        float max_diag = 0.0f;
        float min_diag = 1e9f;
        
        // ���Խ���Ԫ�� - ARM�Ż����Ҽ�ֵ
        for (int i = 0; i < 3; i++) {
            float diag_val = model->P_data[i * 3 + i];
            
            // ��������?
            if (diag_val > max_diag) max_diag = diag_val;
            
            // ������Сֵ
            if (diag_val < min_diag) min_diag = diag_val;
            
            // Ҳ����ʹ��ARM�⣨��Ȼ���ڵ���ֵû�����ƣ�
            // float temp_max, temp_min;
            // arm_max_f32(&diag_val, 1, &temp_max, NULL);
            // arm_min_f32(&diag_val, 1, &temp_min, NULL);
            // max_diag = fmaxf(max_diag, temp_max);
            // min_diag = fminf(min_diag, temp_min);
        }
        
        // ��������������Խ���Ԫ�ع�������Э�������
        if (max_diag / min_diag > 1e6f || max_diag > 1e9f) {
            memset(model->P_data, 0, sizeof(model->P_data));
            for (int i = 0; i < 3; i++) {
                model->P_data[i * 3 + i] = 1000.0f;
            }
        }
    }
}
												 
void PowerModelRLS_update_batch(PowerModelRLS models[], int count,
                               float currents[], float speeds_rpm[],
                               float powers[], float dt) {
    for (int i = 0; i < count; i++) {
        PowerModelRLS_update(&models[i], currents[i], speeds_rpm[i], powers[i], dt);
    }
}
												 
float PowerModelRLS_get_k1(PowerModelRLS* model) {
    return model ? model->k1 : 0.0f;
}

float PowerModelRLS_get_k2(PowerModelRLS* model) {
    return model ? model->k2 : 0.0f;
}

void PowerModelRLS_reset(PowerModelRLS* model) {
    if (!model) return;
    
    model->k1 = 0.1f;
    model->k2 = 1.0f;
    
    // ����P����
    memset(model->P_data, 0, sizeof(model->P_data));
    for (int i = 0; i < 3; i++) {
        model->P_data[i * 3 + i] = 1000.0f;
    }
    
    // ���æ�����
    model->theta_data[0] = 1.0f;
    model->theta_data[1] = model->k1;
    model->theta_data[2] = model->k2;
    
    model->update_count = 0;
}