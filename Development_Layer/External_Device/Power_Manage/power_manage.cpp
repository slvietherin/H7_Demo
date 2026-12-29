/**
 * @file alg_power_control.h
 * @brief 功率分配仲裁器
 */

#include "power_manage.h"


 /**
     * @brief 核心控制逻辑
     * @param limit_w 裁判系统授权功率上限 (W)
     * @param buffer_j 裁判系统剩余缓冲能量 (J)
     * @param motors 电机对象数组
     * @param count 电机数量
     */
void Class_Power_Manager::Control(float limit_w, float buffer_j,  Class_Motor_DJI_C620 *motors, int count) 
{
        float total_pos_power = 0.0f;
        float total_neg_power = 0.0f;

        // 1. 统计总消耗与总补偿
        for (int i = 0; i < count; i++) {
            float p = motors[i].Get_Power_Estimate();
            if (p > 0) total_pos_power += p;
            else total_neg_power += -p; // 发电补偿
        }

        // 2. 计算动态可用功率
        // 如果 buffer 太低，额外多扣除一些功率以强制回充 buffer
        float safety_margin = config.Safe_Reserve_Power;
        if (buffer_j < config.Buffer_Critical_Level) {
            safety_margin += (config.Buffer_Critical_Level - buffer_j) * 0.5f; 
        }

        float available_power = limit_w + total_neg_power - safety_margin;
        if (available_power < 0.0f) available_power = 0.0f;

        // 3. 计算分配因子
        float factor = 1.0f;
        if (total_pos_power > available_power && total_pos_power > 0.01f) {
            factor = available_power / total_pos_power;
        }

        //4. 下发因子
        for (int i = 0; i < count; i++) {
            // 只对消耗能量的电机限幅，发电的电机不限
            if (motors[i].Get_Power_Estimate() > 0) {
                motors[i].Set_Power_Factor(factor);
            } else {
                motors[i].Set_Power_Factor(1.0f);
            }
        }
    }
