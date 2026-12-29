#ifndef POWER_MANAGE_H
#define POWER_MANAGE_H

#include "User_debug_config.h"
#include "motor_dji.h"

/**
 *  @brief
 */

/**
 * @brief 机器人类型宏
 *
 */

#define Hero_Robot 1
#define Infantry_Robot 2
#define Sentry_Robot 3
#define Other_Robot 4

/*机器人类型设置 */
#define Robot_Type Sentry_Robot
/**
 *
 * @brief 机器人功率打表
 */

#if (Robot_Type == Hero_Robot)

// 近战优先
const float Hero_close_frist_power[10] = {
    70.0f, 75.0f, 80.0f, 85.0f, 90.0f, 95.0f, 100.0f, 105.0f, 115.0f, 120.0f};
// 远程优先
const float Hero_process_frist_power[10] = {50.0f, 55.0f, 60.0f, 70.0f, 75.0f,
                                            80.0f, 85.0f, 90.0f, 95.0f, 100.0f};

#elif (Robot_Type == Infantry_Robot)
// 功率优先功率打表
const float Infantry_power_first_power[10] = {60.0f, 65.0f, 70.0f, 75.0f, 80.0f, 85.0f, 
                                             90.0f, 95.0f, 100.0f, 100.0f};

// 血量优先功率打表
const float Infantry_hp_first_power[10] = {45.0f, 50.0f, 55.0f, 60.0f, 65.0f,
                                           70.0f, 75.0f, 80.0f, 90.0f, 100.0f};

#elif (Robot_Type == Sentry_Robot)
// 按照自动模式和姿态模式功率打表

#elif (Robot_Type == Other_Robot)

// 无需进行功率打表
#endif



/**
 * @brief 抽象的功率接口，任何电机只要实现了预估功率获取和因子设置即可接入
 */
struct Struct_Power_Node {
    float (*Get_Predicted_Power)(); // 函数指针或接口：获取预估功率
    void (*Set_Power_Factor)(float); // 函数指针或接口：设置分配因子
};


struct Config {
        float Safe_Reserve_Power = 3.0f;     // 安全预留功率(W)
        float Buffer_Critical_Level = 20.0f; // 缓冲能量临界值(J)，低于此值开始保守缩紧
};


class Class_Power_Manager {
public:

    Config config;
   
    void Control(float limit_w, float buffer_j,  Class_Motor_DJI_C620 *motors, int count);
};

#endif // POWER_MANAGE_H/**
