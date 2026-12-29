

#ifndef C_BOARD_GIMBAL_H
#define C_BOARD_GIMBAL_H

#include "class_timer.h"
#include "gimbal.h"
#include "gimbal_motor.h"
#include "imu.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "omega.h"



// 云台工作模式
enum Enum_Gimbal_Work_Mode {
  Gimbal_Mode_DISABLE = 0, // 禁用
  Gimbal_Mode_TARGET_LOCK, // 锁敌模式
  Gimbal_Mode_Simple_SCAN, // 简单扫描模式,是大yaw不动情况下的小yaw往返扫描
  Gimbal_Mode_PATROL_SCAN, // 巡逻扫描模式，是大yaw持续旋转，小yaw在其基础上做往返扫描
};
// 小Yaw状态
enum Enum_Small_Yaw_State {
  Small_Yaw_State_Normal = 0, // 正常活动
  Small_Yaw_State_Left_Near_Limit, // 接近坐限位
  Small_Yaw_State_Right_Near_Limit, // 接近右限位
  Small_Yaw_State_Left_At_Limit, //到达左限位
  Small_Yaw_State_Right_At_Limit, //到达右限位
};

class Class_Gimbal {
public:
  // 大Yaw: 达妙4310电机 + IMU，MIT模式外置PID
  Class_4310_Joint_With_IMU Motor_Big_Yaw;

  // Pitch: 达妙4310电机 + IMU，MIT模式外置PID
  Class_4310_Joint_With_IMU Motor_Pitch;

  // Class_Motor_DM_Normal Motor_Pitch;

  // 独立的IMU（用于绑定到电机）
  Class_DM_IMU IMU_Big_Yaw;
  Class_DM_IMU IMU_Pitch;

  // 小Yaw: DJI GM6020电机，带Fourier速度滤波
  Class_Filter_GM6020_Joint Motor_Small_Yaw;

  User_Timer Gimbal_Timer;

  Class_Omega Gyro_Motor_Omega;

  void Init();

  inline float Get_Big_Yaw_Angle();

  inline float Get_Small_Yaw_Angle();

  inline float Get_Pitch_Angle();

  inline void Set_Target_Velocity_X(float X);

  inline void Set_Target_Velocity_Y(float Y);

  inline void Set_Target_Omega(float Z);

  inline void Set_Target_Big_Yaw_Angle(float __Big_Yaw_Angle);

  inline void Set_Target_Small_Yaw_Angle(float __Small_Yaw_Angle);

  inline void Set_Target_Pitch_Angle(float __Pitch_Angle);

  // 工作模式相关
  inline Enum_Gimbal_Work_Mode Get_Gimbal_Work_Mode();
  inline void Set_Gimbal_Work_Mode(Enum_Gimbal_Work_Mode __Work_Mode);
  inline Enum_Small_Yaw_State Get_Small_Yaw_State();

  // 巡逻模式参数设置
  inline void Set_Patrol_Big_Yaw_Omega(float __Omega);
  inline void Set_Patrol_Small_Yaw_Amplitude(float __Amplitude);
  inline void Set_Patrol_Small_Yaw_Frequency(float __Frequency);

  // 目标变量,此目标为云台坐标系目标值
  float Target_Big_Yaw_Angle = 0.0f;

  float Target_Small_Yaw_Angle = 0.0f;
  //大小yaw坐标系yaw轴夹角
  float Target_Delta_Yaw_Angle = 0.0f;

  float Target_Pitch_Angle = 0.0f;


  // 给与云台大yaw的底盘跟随速度
  float Target_Velocity_X = 0.0f;
  float Target_Velocity_Y = 0.0f;
  float Target_Omega = 0.0f;

  void RTOS_1000ms_Alive_Callback();

  void RTOS_100ms_Alive_Callback();

  void RTOS_1ms_Calculate_Callback();

protected:
  // 常量
  //  小Yaw相对于大Yaw的机械活动范围 (rad)
  const float Small_Yaw_Angle_Range = 3.0f;

  // 变量
  //  pitch轴最小值
  float Min_Pitch_Angle = -1.0f;
  // pitch轴最大值
  float Max_Pitch_Angle = 1.0f;

  const float Min_Small_Yaw_Angle = -Small_Yaw_Angle_Range / 2.0f;

  const float Max_Small_Yaw_Angle = Small_Yaw_Angle_Range / 2.0f;

  // 此处的目标与实际值是经过处理转换为云台坐标系下的数值
  float Now_Big_Yaw_Angle = 0.0f;

  float Now_Small_Yaw_Angle = 0.0f;

  float Now_Pitch_Angle = 0.0f;

  float Now_Delta_Yaw_Angle = 0.0f;
  //小yaw动态限位
  float Now_Max_Small_Yaw_Angle = Max_Small_Yaw_Angle;

  float Now_Min_Small_Yaw_Angle = Min_Small_Yaw_Angle;

  // 工作模式初始化
  Enum_Gimbal_Work_Mode Gimbal_Work_Mode = Gimbal_Mode_DISABLE;

  // 小Yaw状态
  Enum_Small_Yaw_State Small_Yaw_State = Small_Yaw_State_Normal;

  // 内部函数
  void Self_Resolution();
  // 输出到电机
  void Output_To_Motor();
  // yaw轴就近转位
  void _Motor_Nearest_Transposition();

  // 双Yaw模式控制函数
  void Update_Small_Yaw_State();
  void _Target_Lock_Mode_Control();
  void _Patrol_Scan_Mode_Control(float dt);
  void _Simple_Scan_Mode_Control(float dt);
  void Work_Mode_Control();

  // 巡逻模式参数
  float Patrol_Scan_Timer = 0.0f;          // 扫描计时器
  float Patrol_Big_Yaw_Omega = 0.5f;       // 大Yaw巡逻角速度 (rad/s)
  float Patrol_Small_Yaw_Amplitude = 1.0f; // 小Yaw扫描幅度 (rad)
  float Patrol_Small_Yaw_Frequency = 0.5f; // 小Yaw扫描频率 (Hz)
};

/**
 *
 * @return 大yaw角度
 */
inline float Class_Gimbal::Get_Big_Yaw_Angle()
{ return (Now_Big_Yaw_Angle); }

/**
 *
 * @return 小yaw角度
 */
inline float Class_Gimbal::Get_Small_Yaw_Angle() {
  return (Now_Small_Yaw_Angle);
}

/**
 *
 * @return pitch角度
 */
inline float Class_Gimbal::Get_Pitch_Angle() { return (Now_Pitch_Angle); }



/**
 * @brief 设置大yaw目标角度
 *
 * @param __Big_Yaw_Angle
 */
inline void Class_Gimbal::Set_Target_Big_Yaw_Angle(float __Big_Yaw_Angle) {
  Target_Big_Yaw_Angle = __Big_Yaw_Angle;
}

/**
 * @brief 设置小yaw目标角度
 *
 * @param __Small_Yaw_Angle 目标角度 rad
 */
inline void Class_Gimbal::Set_Target_Small_Yaw_Angle(float __Small_Yaw_Angle) {
  Target_Small_Yaw_Angle = __Small_Yaw_Angle;
}

/**
 * @brief 设定目标pitch角度
 *
 * @param __Pitch_Angle
 */
inline void Class_Gimbal::Set_Target_Pitch_Angle(float __Pitch_Angle) {
  Target_Pitch_Angle = __Pitch_Angle;
}

/**
 * @brief 大Yaw坐标系下的速度
 *
 * @param X
 */
inline void Class_Gimbal::Set_Target_Velocity_X(float X) {
  Target_Velocity_X = X;
}

/**
 * @brief 大yaw坐标系下的速度
 *
 * @param Y
 */
inline void Class_Gimbal::Set_Target_Velocity_Y(float Y) {
  Target_Velocity_Y = Y;
}

/**
 * @brief 大yaw坐标系下的角速度
 *
 * @param Z
 */
inline void Class_Gimbal::Set_Target_Omega(float Z)
{ Target_Omega = Z; }

inline void Class_Gimbal::Set_Patrol_Big_Yaw_Omega(float __Omega)
{ Patrol_Big_Yaw_Omega = __Omega; }

inline void Class_Gimbal::Set_Patrol_Small_Yaw_Amplitude(float __Amplitude)
{ Patrol_Small_Yaw_Amplitude = __Amplitude; }

inline void Class_Gimbal::Set_Patrol_Small_Yaw_Frequency(float __Frequency)
{ Patrol_Small_Yaw_Frequency = __Frequency; }

/**
 * @brief 获取当前工作模式
 * @return 工作模式
 */
inline Enum_Gimbal_Work_Mode Class_Gimbal::Get_Gimbal_Work_Mode() {
  return (Gimbal_Work_Mode);
}

/**
 * @brief 设置工作模式
 * @param __Work_Mode 工作模式
 */
inline void
Class_Gimbal::Set_Gimbal_Work_Mode(Enum_Gimbal_Work_Mode __Work_Mode) {
  Gimbal_Work_Mode = __Work_Mode;
  // 切换模式时重置巡逻计时器
  if (__Work_Mode == Gimbal_Mode_PATROL_SCAN ||
      __Work_Mode == Gimbal_Mode_Simple_SCAN) {
    Patrol_Scan_Timer = 0.0f;
  }
}

/**
 * @brief 获取小Yaw状态
 * @return 小Yaw状态
 */
inline Enum_Small_Yaw_State Class_Gimbal::Get_Small_Yaw_State() {
  return (Small_Yaw_State);
}


#endif // C_BOARD_GIMBAL_H
