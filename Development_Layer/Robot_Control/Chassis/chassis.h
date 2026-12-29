
#ifndef C_BOARD_CHASSIS_H
#define C_BOARD_CHASSIS_H

/**
 * @brief 轮组编号
 * [0] [3]
 * [1] [2]
 * 前x左y上z
 */

/* Includes ------------------------------------------------------------------*/

#include "PID.h"
#include "chassis_motor.h"
#include "imu.h"
#include "motor_dji.h"
#include "power_manage.h"
#include "motor_dm.h"
#include "dr16.h"
/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Specialized,底盘控制方式
 *
 *
 */
enum Enum_Chassis_Control_Method {
  Chassis_Remote_Control = 0, // 遥控器控制
  Chassis_PC_Control,         // 上位机控制
  Chassis_Keyboard_Control,   // 键盘控制
};

/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type {
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_ONLY_WHEEL,
  Chassis_Control_Type_WHEEL_LEG,
  Chassis_Control_Type_Normal
};

/**
 * @brief Specialized, 舵轮底盘类
 *
 */
class Class_Chassis {
public:
  // 底盘速度值PID
  Class_PID PID_Velocity_X;

  // 底盘速度方向PID
  Class_PID PID_Velocity_Y;

  // 底盘角速度PID
  Class_PID PID_Omega;

  Class_DM_IMU Chassis_IMU;

  Class_Motor_DM_Normal Joint_Left;

  Class_Motor_DM_Normal Joint_Right;

  // 轮向电机
  Class_Motor_C620_Fourier<10> Motor_Wheel[6];

  Class_Power_Manager Chassis_Power_Manage;
  // 控制方式
  Enum_Chassis_Control_Method Chassis_Control_Method = Chassis_Remote_Control;

  Class_DR16* dr16;

  float Scan_Cycle = 0.005f;

  float Left_Zero = 0.0f;
  float Right_Zero = 0.0f;
  bool Zero_Calibrated = false;

  void Init(Class_DR16* dr16);

  inline float Get_Target_Wheel_Omega(int i);

  inline float Get_Target_Wheel_Current(int i);

  inline float Get_Now_Motor_Power();

  inline float Get_Now_Wheel_Motor_Power();

  inline float Get_Wheel_Factor();

  inline float Get_Now_Velocity_X();

  inline float Get_Now_Velocity_Y();

  inline float Get_Now_Omega();

  inline float Get_Angle_Pitch();

  inline float Get_Angle_Roll();

  inline float Get_Slope_Direction_X();

  inline float Get_Slope_Direction_Y();

  inline float Get_Slope_Direction_Z();

  inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

  inline float Get_Target_Velocity_X();

  inline float Get_Target_Velocity_Y();

  inline float Get_Target_Omega();

  inline void Set_Power_Limit_Max(float __Power_Limit_Max);

  inline void
  Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

  inline void Set_Target_Velocity_X(float __Target_Velocity_X);

  inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);

  inline void Set_Track_Omega(float __Target_Track_Omega);

  inline void Set_Target_Omega(float __Target_Omega);

  void RTOS_100ms_Alive_Callback();

  void RTOS_1ms_Calculate_Callback();

  void RTOS_Loop_Calculate_Callback();

  void Remote_Control_Joint();   // 遥控器控制关节

  void Base_Remote_Control();

protected:
  // 初始化相关常量

  // 常量
  const float Sqrt2_Div_2 = 0.70710678f;
  const float Chassis_Radius = 0.422805f;//0.223f;
  const float Cos_Wheel_To_X[4] = {Sqrt2_Div_2, Sqrt2_Div_2, -Sqrt2_Div_2,
                                   -Sqrt2_Div_2};
  const float Sin_Wheel_To_X[4] = {-Sqrt2_Div_2, Sqrt2_Div_2, Sqrt2_Div_2,
                                   -Sqrt2_Div_2};
  // 轮组半径
  const float Wheel_Radius = 0.077f;

  // 重心高度
  const float Center_Height = 0.15f;

  // 内部变量

  // 底盘电机角速度目标值
  float Target_Wheel_Omega[6];

  float wheel_dir[6];  // 每个电机的方向系数

  float Omega_Dir[4];

  // 轮向电机静摩擦阻力电流值
  float Static_Resistance_Wheel_Current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  // 轮向电机动摩擦阻力电流值
  float Dynamic_Resistance_Wheel_Current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  // 轮向电机摩擦阻力连续化的角速度阈值
  float Wheel_Resistance_Omega_Threshold = 1.0f;
  // 防单轮超速系数
  float Wheel_Speed_Limit_Factor = 0.5f;

  // 读变量

  // 功率
  float Now_Motor_Power = 0.0f;

  // 轮向电机功率因数
  float Wheel_Factor = 0.0f;

  // 当前速度X
  float Now_Velocity_X = 0.0f;
  // 当前速度Y
  float Now_Velocity_Y = 0.0f;
  // 当前角速度
  float Now_Omega = 0.0f;

  // 底盘相对Odom角度
  float Angle_Pitch = 0.0f;
  float Angle_Roll = 0.0f;
  float Angle_Yaw = 0.0f;

  // 斜坡法向量在底盘方向向量
  float Slope_Direction_X = 0.0f;
  float Slope_Direction_Y = 0.0f;
  float Slope_Direction_Z = 1.0f;

  // 写变量

  // 功率限制上限
  float Power_Limit_Max = 100.0f;

  // 读写变量

  // 底盘控制方法
  Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;

  // 底盘电机电流目标值
  float Target_Wheel_Current[6];

  // 目标速度X
  float Target_Velocity_X = 0.0f;
  // 目标速度Y
  float Target_Velocity_Y = 0.0f;

  //履带目标角度
  float Target_Track_Omega = 0.0f;

  // 目标角速度
  float Target_Omega = 0.0f;

  // 关节电机目标角度
  float Target_Angle = 0.0f;

  // 左腿当前角度
  float Now_Left_Angle = 0.0f;
  // 左腿当前角速度
  float Now_Left_Omega = 0.0f;
  // 右腿当前角度
  float Now_Right_Angle = 0.0f;
  // 右腿当前角速度
  float Now_Right_Omega = 0.0f;

  float Joint_Angle_Max = 1.5f;  // 最大关节角度（rad）

  // 内部函数

  void Self_Resolution();

  void Kinematics_Inverse_Resolution();

  void Output_To_Dynamics();

  void Output_To_Motor();

  void _Power_Limit_Control();

  float __Wheel_Power_Limit_Control(float wheel_available_power,
                                    float wheel_consume_power);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/*
 *
 * @brief 获取轮组目标速度
 *
 */
inline float Class_Chassis::Get_Target_Wheel_Omega(int i) {
  if (i < 4 && i >= 0) {
    return (Target_Wheel_Omega[i]);
  } else {
    return (0.0f);
  }
}

inline float Class_Chassis::Get_Target_Wheel_Current(int i) {
  if (i < 4 && i >= 0) {
    return (Target_Wheel_Current[i]);
  } else {
    return (0.0f);
  }
}

/**
 * @brief 获取功率
 *
 * @return float 功率
 */
inline float Class_Chassis::Get_Now_Motor_Power() { return (Now_Motor_Power); }

/**
 * @brief 获取轮向电机功率因数
 *
 * @return float 轮向电机功率因数
 */
inline float Class_Chassis::Get_Wheel_Factor() { return (Wheel_Factor); }

/**
 * @brief 获取当前速度X
 *
 * @return float 当前速度X
 */
inline float Class_Chassis::Get_Now_Velocity_X() { return (Now_Velocity_X); }

/**
 * @brief 获取当前速度Y
 *
 * @return float 当前速度Y
 */
inline float Class_Chassis::Get_Now_Velocity_Y() { return (Now_Velocity_Y); }

/**
 * @brief 获取当前角速度
 *
 * @return float 当前角速度
 */
inline float Class_Chassis::Get_Now_Omega() { return (Now_Omega); }

/**
 * @brief 获取底盘相对Odom角度
 *
 * @return float 底盘相对Odom角度
 */
inline float Class_Chassis::Get_Angle_Pitch() { return (Angle_Pitch); }

/**
 * @brief 获取底盘相对Odom角度
 *
 * @return float 底盘相对Odom角度
 */
inline float Class_Chassis::Get_Angle_Roll() { return (Angle_Roll); }

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_X() {
  return (Slope_Direction_X);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Y() {
  return (Slope_Direction_Y);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Z() {
  return (Slope_Direction_Z);
}

/**
 * @brief 获取底盘控制方法
 *
 * @return Enum_Chassis_Control_Type 底盘控制方法
 */
inline Enum_Chassis_Control_Type Class_Chassis::Get_Chassis_Control_Type() {
  return (Chassis_Control_Type);
}

/**
 * @brief 获取目标速度X
 *
 * @return float 目标速度X
 */
inline float Class_Chassis::Get_Target_Velocity_X() {
  return (Target_Velocity_X);
}

/**
 * @brief 获取目标速度Y
 *
 * @return float 目标速度Y
 */
inline float Class_Chassis::Get_Target_Velocity_Y() {
  return (Target_Velocity_Y);
}

/**
 * @brief 获取目标速度方向
 *
 * @return float 目标速度方向
 */
inline float Class_Chassis::Get_Target_Omega() { return (Target_Omega); }

/**
 * @brief 设定功率控制上限
 *
 * @return __Power_Limit_Max 功率控制上限
 */
inline void Class_Chassis::Set_Power_Limit_Max(float __Power_Limit_Max) {
  Power_Limit_Max = __Power_Limit_Max;
}

/**
 * @brief 设定底盘控制方法
 *
 * @param __Chassis_Control_Type 底盘控制方法
 */
inline void Class_Chassis::Set_Chassis_Control_Type(
    Enum_Chassis_Control_Type __Chassis_Control_Type) {
  Chassis_Control_Type = __Chassis_Control_Type;
}

/**
 * @brief 设定目标速度X
 *
 * @param __Target_Velocity_X 目标速度X
 */
inline void Class_Chassis::Set_Target_Velocity_X(float __Target_Velocity_X) {
  Target_Velocity_X = __Target_Velocity_X;
}

/**
 * @brief 设定目标速度Y
 *
 * @param __Target_Velocity_Y 目标速度Y
 */
inline void Class_Chassis::Set_Target_Velocity_Y(float __Target_Velocity_Y) {
  Target_Velocity_Y = __Target_Velocity_Y;
}

/**
 * @brief 设定目标速度Y
 *
 * @param __Target_Velocity_Y 目标速度Y
 */
inline void Class_Chassis::Set_Track_Omega(float __Target_Track_Omega) {
  Target_Track_Omega = __Target_Track_Omega;
}

/**
 * @brief 设定目标角速度
 *
 * @param __Target_Omega 目标角速度
 */
inline void Class_Chassis::Set_Target_Omega(float __Target_Omega) {
  Target_Omega = __Target_Omega;
}

#endif // C_BOARD_CHASSIS_H
