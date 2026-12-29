

#ifndef C_BOARD_RBT_CLASS_H
#define C_BOARD_RBT_CLASS_H

#include "sampling_queue.h"
#include "fsm_class.h"
#include "slope_class.h"
#include "PID.h"
#include "booster.h"
#include "chassis.h"
#include "gimbal.h"
#include "dr16.h"
#include "imu.h"
#include "Serial_Debug.h"
#include "class_timer.h"
#include "referee.h"


extern bool robot_1ms_cycle_flag;
extern bool robot_100ms_cycle_flag;
extern bool robot_500ms_cycle_flag ;
extern bool robot_1000ms_cycle_flag ;

/**
 * @brief 长按左键状态类型
 *
 */
enum Enum_FSM_Press_Hold_Status
{
    FSM_Press_Hold_Status_STOP = 0,
    FSM_Press_Hold_Status_FREE,
    FSM_Press_Hold_Status_PRESSED,
    FSM_Press_Hold_Status_CLICK,
    FSM_Press_Hold_Status_HOLD,
};

/**
 * @brief 热量自检测状态类型
 *
 */
enum Enum_FSM_Heat_Detector_Status
{
    FSM_Heat_Detector_Status_CLOSE = 0,
    FSM_Heat_Detector_Status_OPEN,
};

/**
 * @brief 底盘类型
 *
 */
enum Enum_Robot_Chassis_Type
{
    Robot_Chassis_Type_POWER = 0,
    Robot_Chassis_Type_HP,
};

/**
 * @brief 小陀螺类型
 *
 */
enum Enum_Robot_Gyroscope_Type
{
    Robot_Gyroscope_Type_DISABLE = 0,
    Robot_Gyroscope_Type_CLOCKWISE,
    Robot_Gyroscope_Type_COUNTERCLOCKWISE,
};

/**
 * @brief 发射机构类型
 *
 */
enum Enum_Robot_Booster_Type
{
    Robot_Booster_Type_BURST = 0,
    Robot_Booster_Type_CD,
};

class CLASS_ROBOT;

/**
 * @brief Specialized, 长按左键有限自动机
 *
 */
class Class_FSM_Press_Hold : public Class_FSM
{
public:
    CLASS_ROBOT *Robot;

    uint32_t Get_Default_Hold_Time_Threshold();

    void Set_Hold_Time_Threshold(uint32_t __Hold_Time_Threshold);

    void RTOS_1ms_Calculate_Callback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 读变量

    // 默认长按时间阈值, 超出被认为长按
    uint32_t Default_Hold_Time_Threshold = 98;

    // 写变量

    // 长按时间阈值, 超出被认为长按
    uint32_t Hold_Time_Threshold = 98;

    // 读写变量

    // 内部函数
};

/**
 * @brief Specialized, 热量自检测有限自动机
 *
 */
class Class_FSM_Heat_Detector : public Class_FSM
{
public:
    CLASS_ROBOT *Robot;

    float Get_Now_Heat();

    uint32_t Get_Total_Ammo_Num();

    void RTOS_1ms_Calculate_Callback();

protected:
    // 初始化相关常量

    // 常量

    // 最大队列长度
    uint32_t Max_Queue_Size = 100;
    // 电流队列和阈值
    float Current_Queue_Sum_Threshold = 100000.0f;

    // 内部变量

    // 电流值队列
    Class_Queue<float, 100> Current_Queue;
    // 电流值队列和
    float Current_Queue_Sum = 0.0f;

    // 读变量

    // 当前热量
    float Now_Heat = 0.0f;
    // 累计子弹数
    uint32_t Total_Ammo_Num = 0;

    // 写变量

    // 读写变量

    // 内部函数
};

class CLASS_ROBOT
{
public:

    // 长按左键有限自动机
    Class_FSM_Press_Hold FSM_DR16_Left_Mouse_Press_Hold;

    friend class Class_FSM_Press_Hold;

    // 热量自检测逻辑
    Class_FSM_Heat_Detector FSM_Heat_Detector;

    friend class Class_FSM_Heat_Detector;

    // 底盘跟随PID
    Class_PID PID_Chassis_Follow;

    // 超级电容对底盘功率控制PID
    Class_PID PID_Supercap_Chassis_Power;

    // 裁判系统对底盘功率控制PID
    Class_PID PID_Referee_Chassis_Power;

    // 斜坡函数底盘速度x
    Class_Slope Slope_Speed_X;

    // 斜坡函数底盘速度y
    Class_Slope Slope_Speed_Y;

    Class_Slope Slope_Leg_Left_Angle;

    Class_Slope Slope_Leg_Right_Angle;

    // 斜坡函数底盘角速度
    Class_Slope Slope_Omega;

    // 遥控器
    Class_DR16 DR16;


    // 底盘
    Class_Chassis Chassis;

    // 云台
    Class_Gimbal Gimbal;

    // 发射机构
    Class_Booster Booster;

    Class_Serial_Debug Debug;
		
	Class_Referee Referee;


    void Init();

    void RTOS_1000ms_Alive_PeriodElapsedCallback();

    void ROTS_500ms_Alive_PeriodElapsedCallback();

    void RTOS_100ms_Alive_PeriodElapsedCallback();

    void RTOS_100ms_Calculate_Callback();

    void RTOS_1ms_Conmunicate_Callback();

    void RTOS_1ms_Calculate_Callback();

    //和通信时发送数据之前的数据计算过程相关代码统一放进这里，接收的话由中断进行;
    void All_1ms_RTOS_Things();

    void Main_Loop_Things();


protected:
    // 初始化相关常量

    // 常量

    //底盘小陀螺观测系数 
    const float K_Gyro_Omega = 1.0f;
    // DR16摇杆死区
    float DR16_Rocker_Dead_Zone = 0.03f;
    // DR16摇杆对云台yaw灵敏度系数(0.002 * PI表示yaw速度最大时为1rpm)
    float DR16_Rocker_Yaw_Resolution = 0.001f * PI;
    // DR16摇杆对云台pitch灵敏度系数(0.002 * PI表示pitch速度最大时为1rpm)
    float DR16_Rocker_Pitch_Resolution = 0.0005f * PI;
    // DR16鼠标云台yaw灵敏度系数
    float DR16_Mouse_Yaw_Angle_Resolution = 1.0f;
    // DR16鼠标云台pitch灵敏度系数
    float DR16_Mouse_Pitch_Angle_Resolution = 0.6f;
    // DR16滚轮调摩擦轮转速灵敏度系数
    float DR16_Mouse_Friction_Omega_Resolution = 500.0f;

    // 底盘解算方向对底盘速度的前馈
    float AHRS_Chassis_Omega_Feedforward = 0.07f;
    float Chassis_Omega_Feedforward = 0.10f;

    // 内部变量

    // 限制功率控制缓冲能量阈值
    uint16_t Restrict_Enable_Buffer_Energy = 20;
    uint16_t Restrict_Disable_Buffer_Energy = 55;

    // 小陀螺模式是否使能
    Enum_Robot_Gyroscope_Type Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    // 底盘跟随模式是否使能
    bool Chassis_Follow_Mode_Status = true;

    // // 超级电容是否开启, 操作手控制, ctrl+q
    // bool Supercap_Enable = true;
    // // 超级电容加速模式是否使能, 操作手控制, shift
    // bool Supercap_Accelerate_Status = false;
    // // 超级电容是否爆发模式, 操作手控制, ctrl+w
    // bool Supercap_Burst_Mode_Status = false;
    // // 超级电容自动重启状态
    // bool Supercap_Auto_Restart_Flag = false;
    // 自瞄模式是否使能
    bool Manifold_Autoaiming_Status = false;
    // 自瞄优先级
    float Autoaiming_Chassis_Omega_Feedforward = 0.016f;

    // 底盘属性
    Enum_Robot_Chassis_Type Robot_Chassis_Type = Robot_Chassis_Type_HP;
    // 发射机构属性
    Enum_Robot_Booster_Type Robot_Booster_Type = Robot_Booster_Type_CD;
    // 机器人等级
    int32_t Robot_Level = 1;

    // UI初始化属性
    bool UI_Init_Status = false;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数
    void Chassis_Control();

    void Gimbal_Control();

    void Booster_Control();

    void Status_Control();

    void Joint_Control();

};

/**
 * @brief 设定长按时间阈值, 超出被认为长按
 *
 * @param __Hold_Time_Threshold 长按时间阈值, 超出被认为长按
 */
inline void Class_FSM_Press_Hold::Set_Hold_Time_Threshold(uint32_t __Hold_Time_Threshold)
{
    Hold_Time_Threshold = __Hold_Time_Threshold;
}

/**
 * @brief 设定长按时间阈值, 超出被认为长按
 *
 * @param __Hold_Time_Threshold 长按时间阈值, 超出被认为长按
 */
inline uint32_t Class_FSM_Press_Hold::Get_Default_Hold_Time_Threshold()
{
    return (Default_Hold_Time_Threshold);
}

/**
 * @brief 获取当前热量
 *
 * @return float 当前热量
 */
inline float Class_FSM_Heat_Detector::Get_Now_Heat()
{
    return (Now_Heat);
}

/**
 * @brief 获取累计子弹数
 *
 * @return float 累计子弹数
 */
inline uint32_t Class_FSM_Heat_Detector::Get_Total_Ammo_Num()
{
    return (Total_Ammo_Num);
}

#endif //C_BOARD_RBT_CLASS_H
