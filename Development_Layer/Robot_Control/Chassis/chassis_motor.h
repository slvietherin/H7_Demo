#ifndef __CHASSIS_MOTOR_H
#define __CHASSIS_MOTOR_H

#include "filter.h"
#include "motor_dji.h"


/**
 * @brief 傅里叶滤波版 C620 电机
 */
template <uint32_t Order = 10>
class Class_Motor_C620_Fourier : public Class_Motor_DJI_C620 
{
public:
  virtual void Init(FDCAN_HandleTypeDef *hfdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method =
                        Motor_DJI_Control_Method_OMEGA,
                    float __Gearbox_Rate = 3591.0f / 187.0f,
                    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                        Motor_DJI_Power_Limit_Status_DISABLE,
                    float __Current_Max = 16384);


  Class_Filter_Fourier<Order> Filter_Omega;

  Class_Filter_Fourier<5> Filter_Target_Current;

  // 滤波后的角速度
  float after_filter_omega = 0.0f;
  //平滑后的电流值
  float after_filter_target_current = 0.0f;

  virtual  void RTOS_Calculate_Callback() ;
   
  virtual  inline float Get_Now_Omega();

  inline float Get_Real_Omega();


protected:
  void Filter_Omega_Process();

  virtual void PID_Calculate();

};

/* ========== 模板实现 ========== */


template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::Init(FDCAN_HandleTypeDef *hfdcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, float __Gearbox_Rate, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Current_Max) {
  Class_Motor_DJI_C620::Init(hfdcan, __CAN_Rx_ID, __Motor_DJI_Control_Method, __Gearbox_Rate, __Power_Limit_Status, __Current_Max);

  // 滤波器初始化
  Filter_Omega.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 20.0f, 500.0f, 1000.0f);
  Filter_Target_Current.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 100.0f, 500.0f, 1000.0f);
}
/**
 * @brief 角速度滤波处理
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::Filter_Omega_Process()
{

  Filter_Omega.Set_Now(Rx_Data.Now_Omega);
  Filter_Omega.Filter_Calculate();
  Filter_Target_Current.Set_Now(Target_Current);
  Filter_Target_Current.Filter_Calculate();
}

/**
 * @brief RTOS计算回调函数，周期性调用
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::RTOS_Calculate_Callback() 
{
  this->Filter_Omega_Process();
  after_filter_omega = Filter_Omega.Get_Out();
  after_filter_target_current = Filter_Target_Current.Get_Out();

  PID_Calculate();

  float tmp_value = after_filter_target_current + Feedforward_Current;
  Out = tmp_value * Current_To_Out;
  Math_Constrain(&Out, -Current_Max, Current_Max);

  // 计算功率估计值
  Power_Estimate =
      power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, after_filter_target_current,
                      after_filter_omega / Gearbox_Rate);

  Output();

  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE) {
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
  }
}


/**
 * @brief PID计算
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::PID_Calculate() 
{
  switch (Motor_DJI_Control_Method) {
  case (Motor_DJI_Control_Method_CURRENT): {
    break;
  }
  case (Motor_DJI_Control_Method_OMEGA): {
    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(after_filter_omega);
    PID_Omega.PID_Process();

    after_filter_target_current = PID_Omega.Get_Out();

    break;
  }
  case (Motor_DJI_Control_Method_ANGLE): {
    PID_Angle.Set_Target(Target_Angle);
    PID_Angle.Set_Now(Rx_Data.Now_Angle);
    PID_Angle.PID_Process();

    Target_Omega = PID_Angle.Get_Out();

    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(after_filter_omega);
    PID_Omega.PID_Process();

    after_filter_target_current = PID_Omega.Get_Out();

    break;
  }
  default: {
    after_filter_target_current = 0.0f;

    break;
  }
  }
}



/**
 * @brief 获取当前角速度
 *
 * @return float 当前角速度
 */
template <uint32_t Order>
inline float Class_Motor_C620_Fourier<Order>::Get_Now_Omega() {
    return after_filter_omega;
  }

/**
 * @brief 获取实际角速度（未滤波）
 *
 * @return float 实际角速度
 */
template <uint32_t Order>
inline float Class_Motor_C620_Fourier<Order>::Get_Real_Omega() {
    return Rx_Data.Now_Omega;
  }

#endif
