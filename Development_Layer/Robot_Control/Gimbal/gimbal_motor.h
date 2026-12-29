#ifndef __GIMBAL_MOTOR_H_
#define __GIMBAL_MOTOR_H_

#include "drv_math.h"
#include "filter.h"
#include "imu.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "stm32h7xx_hal_rcc_ex.h"
#include "omega.h"

/**
 * @brief 云台轴类型
 *
 */
typedef enum { The_Pitch = 0, The_Yaw } Gimbal_Axis_Type;

/**
 * @brief 这是一坨针对云台关节电机的达妙电机类复写
 *
 */
class Class_4310_Joint_With_IMU : public Class_Motor_DM_Normal {
public:
  void Init(FDCAN_HandleTypeDef *hcan, uint16_t __CAN_Rx_ID, uint16_t __CAN_Tx_ID,
            Gimbal_Axis_Type __axis_type,
            Enum_Motor_DM_Control_Method __Motor_DM_Control_Method =
                Motor_DM_Control_Method_NORMAL_MIT,
            float __Angle_Max = 12.5f, float __Omega_Max = 30.0f,
            float __Torque_Max = 10.0f, float __Current_Max = 10.261194f);

  void Bind_IMU(Class_DM_IMU *__IMU);

  Gimbal_Axis_Type axis_type;

  Class_PID PID_Angle;

  Class_PID PID_Omega;

  Class_DM_IMU *Motor_Absolute_Angle;

  Class_Filter_Kalman Filter_Omega_DM_4310;

  virtual inline float Get_Now_Angle();

  inline float Get_Real_Angle();

  inline float Get_Target_Angle();

  virtual inline float Get_Now_Omega();

  inline float Get_Real_Omega();

  inline void Set_Target_Angle(float __Target_Angle);

  inline void Set_Control_FeedForward_Omega(float feedforward);

  virtual void RTOS_100ms_Alive_Callback();

  void RTOS_1ms_Calculate_Callback();

private:
  // 电机反馈的角速度
  float after_filter_Omega = 0.0f;

  float Target_Angle = 0.0f;

  float Control_FeedForward_Omega = 0.0f;

  void PID_Calculate();

  virtual void Output();
};

class Class_GM6020_Joint_With_IMU : public Class_Motor_DJI_GM6020 {
public:
  void Init(FDCAN_HandleTypeDef *hfdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
            Gimbal_Axis_Type __axis_type = The_Pitch,
            Enum_Motor_DJI_Control_Method Motor_DJI_Control_Method =
                Motor_DJI_Control_Method_ANGLE,
            int32_t __Encoder_Offset = 0,
            Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version =
                Motor_DJI_GM6020_Driver_Version_DEFAULT,
            Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                Motor_DJI_Power_Limit_Status_DISABLE,
            float __Voltage_Max = 25000.0f, float __Current_Max = 16384.0f);

  void Bind_IMU(Class_DM_IMU *__IMU);

  Gimbal_Axis_Type axis_type;

  Class_DM_IMU *Motor_Absolute_Angle;

  Class_Filter_Fourier<10> Filter_Omega_GM6020;

  virtual inline float Get_Now_Angle();

  inline float Get_Real_Angle();

  virtual inline float Get_Now_Omega();

  inline float Get_Real_Omega();

  virtual void RTOS_Calculate_Callback();

private:
  float after_filter_Omega = 0.0f;

  // 内部函数
  virtual void PID_Calculate();

  virtual void Power_Limit_Control();
};

class Class_Filter_GM6020_Joint : public Class_Motor_DJI_GM6020 {
public:
  void Init(FDCAN_HandleTypeDef *hfdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,Class_Omega *Kalman_Filter,
            Enum_Motor_DJI_Control_Method Motor_DJI_Control_Method =
                Motor_DJI_Control_Method_ANGLE,
            int32_t __Encoder_Offset = 0,
            Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version =
                Motor_DJI_GM6020_Driver_Version_DEFAULT,
            Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                Motor_DJI_Power_Limit_Status_DISABLE,
            float __Voltage_Max = 25000.0f, float __Current_Max = 16384.0f);         

  virtual inline float Get_Now_Omega();

  inline float Get_Real_Omega();

  virtual void RTOS_Calculate_Callback();

private:
  float after_filter_Omega = 0.0f;

  Class_Omega *Kalman_Filter_Omega;
  // 内部函数
  virtual void PID_Calculate();

  virtual void Power_Limit_Control();
};

/**
 * @brief 外置目标角度值
 *
 * @param __Target_Angle
 */
inline void Class_4310_Joint_With_IMU::Set_Target_Angle(float __Target_Angle) {
  Target_Angle = __Target_Angle;
}

/**
 * @brief 设置前馈速度，用于小陀螺云台自稳
 *
 * @param feedforward
 */
inline void
Class_4310_Joint_With_IMU::Set_Control_FeedForward_Omega(float feedforward) {
  Control_FeedForward_Omega = feedforward;
}

inline float Class_4310_Joint_With_IMU::Get_Target_Angle() {
  return (Target_Angle);
}

/**
 * @brief 复写
 *
 * @return float
 */
inline float Class_4310_Joint_With_IMU::Get_Now_Angle() {
  if (axis_type == The_Yaw) {
    return (Motor_Absolute_Angle->Total_Angle_Yaw * DEG_TO_RAD);
  } else {
    return (Motor_Absolute_Angle->Get_Angle_Pitch() * DEG_TO_RAD);
  }
}

/**
 *
 */
inline float Class_4310_Joint_With_IMU::Get_Real_Angle() {
  return (Rx_Data.Now_Angle);
}

/**
 * @brief 滤波后的角速度
 *
 * @return float
 */
inline float Class_4310_Joint_With_IMU::Get_Now_Omega() {
  return after_filter_Omega;
}

inline float Class_4310_Joint_With_IMU::Get_Real_Omega() {
   return (Rx_Data.Now_Omega);
}

inline float Class_Filter_GM6020_Joint::Get_Now_Omega() {
  return after_filter_Omega;
}

inline float Class_Filter_GM6020_Joint::Get_Real_Omega() {
  return (Rx_Data.Now_Omega);
}

inline float Class_GM6020_Joint_With_IMU::Get_Now_Omega() {
  return after_filter_Omega;
}

inline float Class_GM6020_Joint_With_IMU::Get_Now_Angle() {
  if (axis_type == The_Yaw) {
    return (Motor_Absolute_Angle->Get_Angle_Yaw());
  } else {
    return (Motor_Absolute_Angle->Get_Angle_Pitch());
  }
}

inline float Class_GM6020_Joint_With_IMU::Get_Real_Omega() {
  return (Rx_Data.Now_Omega);
}

inline float Class_GM6020_Joint_With_IMU::Get_Real_Angle() {
  return (Rx_Data.Now_Angle);
}

#endif
